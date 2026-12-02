#!/usr/bin/env python3
"""
t10_check.py - the T10 dry-run checker (task T10 part B item 5; Dev 2).

It looks at what the drones REALLY flew in a dry run (the fake autopilot's positions at 10 Hz,
from mission/tools/t10_dry_run.py), not at the conductor's plan, and checks the acceptance:

    separation   closest pair of airborne drones (>= R_SAFE; count of samples below)
    radio        every airborne drone joined to the GCS by hops <= R_COMM (count of 1 s samples cut)
    fence        samples outside the V corridor (fence depth < 0)
    battery      every sortie <= cap - reserve (the conductor's own limit)
    speed        peak horizontal speed (the 10 m/s rule allows the autopilot's own overshoot)
    tracking     tracking error p99 / p99.9 / max (the margin is set from this)
    CPA brake    firings (each one is a conductor bug: acceptance 0)
    tick         conductor tick time mean / p99 / max (acceptance <= 100 ms)
    end          every drone down; cert_lost from the conductor's report

Used as a module by the dry run (check(c, cfg, params, r)), or on saved JSON:
    python -m analysis.t10_check runs/t10/dry/b001/seed_*.json   -> a markdown table
"""
import json
import sys

import numpy as np

AIR_Z = 1.0


def check(c, cfg, params, r):
    from mission.conductor.checks import radio_miss
    names, H, dt = r["names"], r["hist"], r["dt"]
    if len(H) == 0:
        return dict(error="no samples")
    T, N, _ = H.shape
    air = H[:, :, 2] > AIR_Z
    r_safe, r_comm = float(params["R_SAFE"]), float(params["R_COMM"])
    # separation
    best, where, breaches = np.inf, None, 0
    for i in range(N - 1):
        d = np.linalg.norm(H[:, i + 1:] - H[:, i:i + 1], axis=2)
        d = np.where(air[:, i:i + 1] & air[:, i + 1:], d, np.inf)
        breaches += int((d < r_safe).sum())
        k = int(np.argmin(d))
        ti, j = divmod(k, d.shape[1])
        if d[ti, j] < best:
            best, where = float(d[ti, j]), (names[i][-2:], names[i + 1 + j][-2:], round(r["t0"] + ti * dt, 1))
    # radio, once per second
    step = max(1, int(round(1.0 / dt)))
    P, A = H[::step].transpose(1, 0, 2), air[::step].T
    miss = radio_miss(P, A, c.geo.gcs, r_comm)
    cut_s = int(miss.any(axis=1).sum())
    first_cut = None
    if cut_s:
        ti = int(np.nonzero(miss.any(axis=1))[0][0])
        first_cut = (round(r["t0"] + ti * step * dt, 1), [names[k][-2:] for k in np.nonzero(miss[ti])[0]])
    cut_by = radio_cut_causes(c, r, P, A, miss, step, r_comm)
    # fence: the V corridor (air only)
    fence = c.plan.fence
    out_n, worst = 0, 0.0
    for s, k in zip(*np.nonzero(air[::step])):
        x, y = float(H[s * step, k, 0]), float(H[s * step, k, 1])
        if not c.geo.inside_v(np.array([x]), np.array([y]), 0.0)[0]:
            dp = fence.depth(x, y)
            if dp < 0:
                out_n += 1
                worst = min(worst, dp)
    # battery
    limit = float(c.sc.cap_s - c.sc.reserve_s)
    longest, over, open_ = 0.0, [], []
    for n, ss in r["sorties"].items():
        for a, b in ss:
            if b is None:
                open_.append(n[-2:])
                b = r["t1"]
            L = b - a
            longest = max(longest, L)
            if L > limit:
                over.append((n[-2:], round(L), round(a)))
    # speed (horizontal, airborne both samples)
    v = np.linalg.norm(np.diff(H[:, :, :2], axis=0), axis=2) / dt
    v = np.where(air[1:] & air[:-1], v, 0.0)
    E = r["err"]
    e_air = E[air[: len(E)]] if len(E) else np.zeros(0)
    # Review 2 item 1d: the tracking error by flight phase (what uses up the 4 m margin), over the
    # samples where the drone FLEW its track (the follower's own error); the share of the phase's
    # time it spent holding (1c: more than 8 m off, waiting for a re-timed track) or braking
    by_phase = {}
    if r.get("phase") is not None and len(E):
        from mission.tools.t10_dry_run import PHASES
        Ph = np.asarray(r["phase"])[: len(E)]
        Ac = np.asarray(r["act"])[: len(E)] if r.get("act") is not None else np.ones_like(Ph)
        for code, name in enumerate(PHASES):
            if name == "ground":
                continue
            inph = (Ph == code) & (air[: len(E)] | (Ac == 4))
            if inph.sum() < 10:
                continue
            fly = inph & ((Ac == 1) | (Ac == 4))
            e = E[fly] if fly.any() else np.zeros(1)
            by_phase[name] = dict(n=int(inph.sum()), p50=round(float(np.percentile(e, 50)), 2),
                                  p99=round(float(np.percentile(e, 99)), 2), max=round(float(e.max()), 2),
                                  over_4m_pct=round(float((e > 4.0).mean()) * 100, 2),
                                  holding_pct=round(float(((Ac == 2) & inph).sum()) / inph.sum() * 100, 1),
                                  braking_pct=round(float(((Ac == 3) & inph).sum()) / inph.sum() * 100, 1))
    ticks = np.asarray(r["tick_ms"] or [0.0])
    rep = c.report()
    cnt = r["counters"]
    return dict(
        min_sep_m=round(best, 2), min_sep_where=where, breach_samples=breaches,
        radio_cut_s=cut_s, radio_first_cut=first_cut, radio_cut_by=cut_by,
        fence_out_s=out_n, fence_worst_m=round(worst, 2),
        longest_sortie_s=round(longest), sortie_limit_s=round(limit), over_limit=over, open_sorties=open_,
        vmax_mps=round(float(v.max()), 2),
        trk_p99_m=round(float(np.percentile(e_air, 99)), 2) if e_air.size else 0.0,
        trk_p999_m=round(float(np.percentile(e_air, 99.9)), 2) if e_air.size else 0.0,
        trk_max_m=round(float(e_air.max()), 2) if e_air.size else 0.0,
        cpa_brakes=cnt["cpa_brakes"], cpa_events=cnt["cpa_events"][:8],
        holds=cnt.get("holds"), hold_events=cnt.get("hold_events", [])[:8], forced_brakes=cnt.get("forced_brakes"),
        cpa_straight_predictions=cnt.get("cpa_straight_predictions"),
        cmd_max_3d_mps=cnt.get("gov_max_cmd_3d_mps"), real_max_3d_mps=cnt.get("real_max_3d_mps"),
        gov_fence_clamped=cnt.get("gov_fence_clamped"), gov_leash=cnt.get("gov_leash"),
        trk_by_phase=by_phase,
        track_rewrites=cnt.get("rewrites"), track_rewrite_max_m=cnt.get("rewrite_max_m"),
        rewrite_events=cnt.get("rewrite_events", [])[:10],
        tracks_sent=cnt["tracks_sent"], tracks_lost=cnt["tracks_lost"],
        tick_ms_mean=round(float(ticks.mean()), 1), tick_ms_p99=round(float(np.percentile(ticks, 99)), 1),
        tick_ms_max=round(float(ticks.max()), 1),
        all_down=bool(c.all_down(r["t1"])), end_s=round(r["t1"]),
        cert_lost=rep.get("cert_lost", 0), handovers=rep.get("handovers_done"), jobs=rep.get("jobs"),
        top_refusals=dict(list(rep.get("refusals", {}).items())[:4]),
    )


def _state_name(r, ti_full, k):
    """The cut drone's state for T10 Review 3 item 2: its flight phase (harness), "holding" when
    the follower held it (act 2), "braking" (act 3). Groups: worker (place), spare out (lift-off,
    climb, corridor, ride), beside (beside, slide), going home (climb-out, home, descent)."""
    from mission.tools.t10_dry_run import PHASES
    if r.get("act") is not None and ti_full < len(r["act"]):
        a = int(np.asarray(r["act"])[ti_full, k])
        if a == 2:
            return "holding"
        if a == 3:
            return "braking"
    if r.get("phase") is None or ti_full >= len(r["phase"]):
        return "?"
    ph = PHASES[int(np.asarray(r["phase"])[ti_full, k])]
    return {"place": "worker", "lift-off": "spare out", "climb": "spare out", "corridor": "spare out",
            "ride": "spare out", "beside": "beside", "slide": "beside", "climb-out": "going home",
            "home": "going home", "descent": "going home"}.get(ph, ph)


def radio_cut_causes(c, r, P, A, miss, step, r_comm, max_samples=400):
    """T10 Review 3 item 2: every cut second split by (a) the cut drone's state and (b) the drone
    whose absence cut it: the first other airborne drone that, put back where its committed track
    says it should be (the conductor's c.R), joins the cut drone to the GCS again ("plan" = none:
    the plan itself has no link there; "?" = no single drone explains it). Returns
    dict(by_state={state: drone-seconds}, by_culprit={name: seconds}, by_culprit_state={state: s})."""
    from mission.conductor.checks import radio_miss
    names = r["names"]
    T = miss.shape[0]
    rows = np.nonzero(miss.any(axis=1))[0]
    by_state, by_culprit, by_cstate = {}, {}, {}
    if len(rows) == 0:
        return dict(by_state={}, by_culprit={}, by_culprit_state={})
    pick = rows if len(rows) <= max_samples else rows[np.linspace(0, len(rows) - 1, max_samples).astype(int)]
    scale = len(rows) / len(pick)
    for ti in pick:
        ti_full = int(ti * step)
        t = r["t0"] + ti_full * r["dt"]
        cut = np.nonzero(miss[ti])[0]
        for k in cut:
            s = _state_name(r, ti_full, int(k))
            by_state[s] = by_state.get(s, 0.0) + scale
        # the planned positions now (committed tracks; the drone's own index in c.R)
        Pp = P[:, ti:ti + 1].copy()
        plan = np.array([c.R[n][c.i(t)] if n in c.R else Pp[j, 0] for j, n in enumerate(names)], float)
        Aj = A[:, ti:ti + 1]
        if radio_miss(plan[:, None, :], Aj, c.geo.gcs, r_comm)[0][cut].all():
            culprit = "plan"
        else:
            culprit = "?"
            off = np.linalg.norm(Pp[:, 0] - plan, axis=1)
            for j in np.argsort(-off):
                if off[j] < 4.0:
                    break
                Q = Pp.copy()
                Q[j, 0] = plan[j]
                if not radio_miss(Q, Aj, c.geo.gcs, r_comm)[0][cut].any():
                    culprit = names[j][-2:]
                    cs = _state_name(r, ti_full, int(j))
                    by_cstate[cs] = by_cstate.get(cs, 0.0) + scale
                    break
        by_culprit[culprit] = by_culprit.get(culprit, 0.0) + scale
    rnd = lambda d: {k: round(v) for k, v in sorted(d.items(), key=lambda kv: -kv[1])}
    return dict(by_state=rnd(by_state), by_culprit=rnd(by_culprit), by_culprit_state=rnd(by_cstate))


def passed(m, r_safe=None):
    """The acceptance on one seed."""
    return (m.get("breach_samples", 1) == 0 and m.get("radio_cut_s", 1) == 0 and m.get("fence_out_s", 1) == 0
            and not m.get("over_limit") and m.get("cpa_brakes", 1) == 0 and m.get("cert_lost", 1) == 0
            and m.get("all_down", False) and m.get("tick_ms_max", 1e9) <= 100.0)


COLS = ["seed", "loss", "ber", "min_sep_m", "breach_samples", "radio_cut_s", "fence_out_s", "longest_sortie_s",
        "over_limit", "cmd_max_3d_mps", "real_max_3d_mps", "trk_p99_m", "trk_p999_m", "cpa_brakes", "holds", "cert_lost",
        "handovers", "tick_ms_max", "all_down", "end_s"]


def table(rows):
    out = ["| " + " | ".join(COLS + ["pass"]) + " |", "|" + "---|" * (len(COLS) + 1)]
    for m in rows:
        out.append("| " + " | ".join(str(m.get(k, "")) for k in COLS) + f" | {'yes' if passed(m) else 'NO'} |")
    return "\n".join(out)


def main():
    rows = []
    for p in sys.argv[1:]:
        with open(p) as f:
            rows.append(json.load(f))
    rows.sort(key=lambda m: (m.get("loss", 0), m.get("seed", 0)))
    print(table(rows))
    print(f"\n{sum(passed(m) for m in rows)} of {len(rows)} seeds pass")


if __name__ == "__main__":
    main()
