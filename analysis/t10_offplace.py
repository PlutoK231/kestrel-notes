#!/usr/bin/env python3
"""
t10_offplace.py - T10 Review 3 item 1b: every case of a WORKER (a surveyor or relay on its place)
more than 8 m off its track, in the follower-flown dry run: which drone, in which phase, and what
came just before.

    python -m analysis.t10_offplace --seed 4 [--limit 8] [--set conductor.x=y ...] [--out FILE.json]

For every episode (a run of 10 Hz samples with the tracking error above --limit while the drone's
phase is "place"; gaps under 2 s joined) it prints:
  drone, role, from / for how long, the largest error, how far along / across the track it was,
  and the 20 s BEFORE: its phases, what its pilot did (fly / hold / brake), the nearest CPA brake,
  hold and re-written-track events, its track's speed and turn there, and the drone's own speed.
"""
import argparse
import json
import sys

import numpy as np

from mission.tools import t10_dry_run as D


def episodes(mask, dt, join_s=2.0):
    idx = np.nonzero(mask)[0]
    if len(idx) == 0:
        return []
    out, a, b = [], idx[0], idx[0]
    for i in idx[1:]:
        if (i - b) * dt > join_s:
            out.append((a, b))
            a = i
        b = i
    out.append((a, b))
    return out


def trace(seed, sets, limit=8.0, before_s=20.0, stop_at=None):
    c, cfg, params = D.build(sets)
    r = D.run(c, cfg, params, seed=seed, stop_at=stop_at)
    names, dt, t0 = r["names"], r["dt"], r["t0"]
    err, ph, act, H = r["err"], r["phase"], r["act"], r["hist"]
    role = {}
    for kind, lst in c.sp.roster.items():
        for k, n in enumerate(lst):
            role[n] = f"{kind} {k}"
    cnt = r["counters"]
    rows = []
    for k, n in enumerate(names):
        work = ph[:, k] == D.PH["place"]
        for a, b in episodes(work & (err[:, k] > limit), dt):
            ta, tb = t0 + a * dt, t0 + b * dt
            a0 = max(0, a - int(before_s / dt))
            phases = [D.PHASES[p] for p in ph[a0:a + 1, k]]
            seq = [phases[0]] + [p for i, p in enumerate(phases[1:]) if p != phases[i]]
            acts = act[a0:b + 1, k]
            # the plan there: the committed track's speed and the drone's own
            i_a = c.i(ta)
            R = c.R[n]
            pv = np.linalg.norm(np.diff(R[max(0, i_a - 40):i_a + 2], axis=0), axis=1) / c.g.dt
            dv = np.linalg.norm(np.diff(H[a0:a + 1, k], axis=0), axis=1) / dt
            near = lambda evs: [e for e in evs if e[1] == n[-2:] and ta - before_s <= e[0] <= tb]
            # along / across: the drone relative to its planned point, in the track's direction
            i_m = a + int(np.argmax(err[a:b + 1, k]))
            tm = t0 + i_m * dt
            j = c.i(tm)
            d = H[i_m, k] - R[j]
            u = R[min(j + 1, len(R) - 1)] - R[max(j - 1, 0)]
            un = np.linalg.norm(u[:2])
            along = float(d[:2] @ u[:2] / un) if un > 0.5 else None
            rows.append(dict(
                seed=seed, drone=n[-2:], role=role.get(n, c.state.get(n)), t_from=round(ta, 1), dur_s=round(tb - ta + dt, 1),
                max_err_m=round(float(err[a:b + 1, k].max()), 1), along_m=None if along is None else round(along, 1),
                dz_m=round(float(d[2]), 1), phases_before=seq,
                fly_s=round(float((acts == 1).sum() * dt), 1), hold_s=round(float((acts == 2).sum() * dt), 1),
                brake_s=round(float((acts == 3).sum() * dt), 1),
                plan_v_before=[round(float(pv.min()), 1), round(float(pv.max()), 1)] if len(pv) else None,
                own_v_before=[round(float(dv.min()), 1), round(float(dv.max()), 1)] if len(dv) else None,
                cpa=near(cnt["cpa_events"])[:3], holds=near(cnt["hold_events"])[:3], rewrites=near(cnt["rewrite_events"])[:3],
                pos=[round(float(x), 1) for x in H[i_m, k]]))
    rows.sort(key=lambda e: e["t_from"])
    work_s = float((ph == D.PH["place"]).sum() * dt)
    return dict(seed=seed, episodes=rows, worker_seconds=round(work_s), off_seconds=round(sum(e["dur_s"] for e in rows), 1),
                end_s=round(r["t1"], 1), holds=cnt["holds"], cpa_brakes=cnt["cpa_brakes"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--limit", type=float, default=8.0)
    ap.add_argument("--stop-at", type=float, default=None)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--out")
    a = ap.parse_args()
    out = trace(a.seed, a.set, a.limit, stop_at=a.stop_at)
    for e in out["episodes"]:
        print(json.dumps(e))
    print(json.dumps({k: v for k, v in out.items() if k != "episodes"} | {"n": len(out["episodes"])}))
    if a.out:
        json.dump(out, open(a.out, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
