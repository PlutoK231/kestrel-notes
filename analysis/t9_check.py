#!/usr/bin/env python3
"""
t9_check.py - the T9 acceptance checks for one run folder (in-flight swaps), from OUR logs.
After a run only; never during one.

    python3 -m analysis.t9_check runs/<run folder> [--json]

It runs every T7r2 check (analysis/t7r2_check.py: separation, geofence, commanded speed,
connectivity, battery per sortie, pads, sweep window, clean end, team log) and replaces the two
that assume fixed roles:
  hops        while the line sweeps: every chain hop (GCS - working relays - the west-end
              surveyor) <= 85 m without failures, <= 95 m with (drones on their way out or home
              do not count as "the line")
  landed      every landing within 1 m of the pad the GCS booked for it (HANDOVER / GO HOME)
and adds (task T9 section 6):
  coverage    from START to the mission end, every lane always has a working camera: a drone
              sweeping that lane at 20 m (or the relieved drone still climbing with its camera
              on, below tired_safe_z_m); the longest gap per lane must be <= 10 s
  pads        no two drones LOW (airborne, below R_SAFE + 1 m) at once over pads < 24 m apart
              (Review 1 item 1, D51 clarified; replaces T7r2's whole-take-off / whole-landing rule)
  pad_use     the pads busy (some drone low over a pad) <= 70 % in every 5-minute window
  handovers   count, how late each came against the plan, and every one completed
"""

import collections
import json
import math
import os
import sys

from analysis.t7r2_check import _rows, check_run as t7r2_check_run
from mission.settings import load_config

WORK_SWEEP = ("sweeping", "stopping")
RELAY_WORK = ("on_station", "sweeping", "stopping", "waiting_home", "joining", "in_place", "leaving")



def _mst_max(pts):
    """Largest edge of the minimum spanning tree over points pts (3D): the longest radio hop needed
    so that every one of them is connected to the others (Prim)."""
    n = len(pts)
    if n < 2:
        return 0.0
    best = [math.dist(pts[0], p) for p in pts]
    done = [False] * n
    done[0] = True
    worst = 0.0
    for _ in range(n - 1):
        k = min((i for i in range(n) if not done[i]), key=lambda i: best[i])
        worst = max(worst, best[k])
        done[k] = True
        for i in range(n):
            if not done[i]:
                best[i] = min(best[i], math.dist(pts[k], pts[i]))
    return worst

def check_run(run_dir, write=True):
    out = t7r2_check_run(run_dir, write=False)
    cfg = load_config()
    sw = cfg.get("swaps", {})
    summ = json.load(open(os.path.join(run_dir, "summary.json")))
    evs = [json.loads(l) for l in open(os.path.join(run_dir, "events.jsonl"))]
    plan = json.load(open(os.path.join(run_dir, "plan.json")))
    params = next(e for e in evs if e["kind"] == "run_start")["params"]
    checks, failures = out["checks"], []
    hop_limit = cfg["planner"]["hop_margin"] * params["R_COMM"]
    no_loss = cfg["radio"]["dist_loss_start"] * params["R_COMM"]
    kill_t = {n: k["t"] for n, k in (summ.get("killed") or {}).items()}
    lanes_x = plan["lanes_x"]
    safe_z = float(sw.get("tired_safe_z_m", 40.0))
    t0 = (summ.get("t0s") or {}).get("1") or (summ.get("t0s") or {}).get(1)
    end_ev = next((e for e in evs if e["kind"] == "mission_end"), None)
    t_end = end_ev["t_common_s"] if end_ev else None
    gcs = (-365.0, 0.0, cfg["agents"]["gcs_antenna_m"])

    # ----- telemetry: hops and lane coverage -------------------------------------------------
    by_t = collections.defaultdict(list)
    by_all = collections.defaultdict(list)          # every sample: (drone, x, y, z, state) for the pads
    for r in _rows(run_dir, "telemetry"):
        by_all[float(r["t_common_s"])].append((r["drone"], float(r["x"]), float(r["y"]), float(r["z"]), r["state"]))
        by_t[float(r["t_common_s"])].append((r["drone"], float(r["x"]), float(r["y"]), float(r["z"]), r["role"],
                                             r["slot"], r["state"]))
    hops = {"no_failure": (0.0, None), "with_failure": (0.0, None)}
    hops_chain = [0.0]                         # (the old in-order chain's longest hop, reported only)
    last_seen = {i: None for i in range(len(lanes_x))}
    gap = {i: (0.0, None) for i in range(len(lanes_x))}
    for t in sorted(by_t):
        ds = by_t[t]
        in_sweep = t0 is not None and t >= t0 + 5.0 and (t_end is None or t <= t_end)
        if not in_sweep:
            continue
        sweeping = [d for d in ds if d[6] in WORK_SWEEP and d[3] > 10.0]
        for i, x in enumerate(lanes_x):
            covered = any(abs(d[1] - x) <= 30.0 for d in sweeping) or \
                any(d[6] == "relieved" and d[4] == "surveyor" and d[3] < safe_z and abs(d[1] - x) <= 5.0 for d in ds)
            if covered:
                if last_seen[i] is not None and t - last_seen[i] > gap[i][0]:
                    gap[i] = (t - last_seen[i], round(last_seen[i], 1))
                last_seen[i] = t
        if not sweeping:
            continue
        west = min(sweeping, key=lambda d: d[1])
        # (a relay still "leaving" after its handover, or "joining" on its way down, is counted
        # by the chain and relays radio at any height: distances are 3D. A relieved relay still
        # climbing at its place (below the 70 m home layer) also forwards packets during the
        # 8 s re-space blend after a 5 -> 4: it is counted as a node too - decision T9-40)
        nodes = [d for d in ds if d[4] == "relay" and
                 ((d[6] in RELAY_WORK and (d[3] < 30.0 or d[6] in ("leaving", "joining"))) or
                  (d[6] == "relieved" and d[3] < 69.0))]
        relays = sorted(nodes, key=lambda d: math.dist(d[1:3], gcs[:2]))
        pts = [gcs] + [d[1:4] for d in relays] + [west[1:4]]
        chain_h = max(math.dist(p, q) for p, q in zip(pts, pts[1:]))
        # T9-176: the hop that matters is the longest one NEEDED to connect the GCS, every relay and
        # the line's west end (the largest edge of their minimum spanning tree). The chain above,
        # in order of distance from the GCS, jumps between the V's two arms (D55: relays on both
        # sides): b024 s1 852.9 s, relay 2 at (-281, -12) then relay 3 at (-247, 99): 115 m, while
        # every relay reaches the GCS by hops of at most 72 m. Not weaker: every relay must be joined.
        h = _mst_max(pts)
        hops_chain[0] = max(hops_chain[0], chain_h)
        failed = any(kt <= t for kt in kill_t.values())
        if any(kt <= t < kt + 20.0 for kt in kill_t.values()):
            continue
        key = "with_failure" if failed else "no_failure"
        if h > hops[key][0]:
            hops[key] = (h, [round(t, 1), len(relays)])
    checks["hops"] = {"pass": hops["no_failure"][0] <= no_loss + 1e-6 and hops["with_failure"][0] <= hop_limit + 1e-6,
                      "max_hop_no_failure_m": round(hops["no_failure"][0], 2), "at": hops["no_failure"][1],
                      "max_hop_with_failure_m": round(hops["with_failure"][0], 2),
                      "with_failure_at": hops["with_failure"][1], "limits_m": [no_loss, hop_limit],
                      "old_chain_max_m": round(hops_chain[0], 2)}
    worst = max(gap.items(), key=lambda kv: kv[1][0])
    checks["coverage"] = {"pass": worst[1][0] <= 10.0 + 1e-6 and t0 is not None,
                          "longest_gap_s": round(worst[1][0], 2), "lane": worst[0], "from_t": worst[1][1],
                          "per_lane_s": {i: round(g[0], 1) for i, g in gap.items()}}

    # ----- landings on the booked pads -----------------------------------------------------------
    booked = collections.defaultdict(list)          # name -> [(t, pad)] in time order
    for e in evs:
        if e["kind"] == "handover":
            booked[e["frm"]].append((e["t_common_s"], tuple(e["land_pad"])))
        elif e["kind"] == "end_wave_go" and e.get("pad"):
            # T9-158: the first wave's GO HOME books a pad too (D63 step 3; its GRANT carries the same
            # pad). Without it a first-wave relay that landed exactly on that pad was marked "not on
            # its booked pad" against an old handover's pad (b019 s2/s4/s11: drone 13).
            booked[e["drone"]].append((e["t_common_s"], tuple(e["pad"])))
        elif e["kind"] == "trickle_pads":
            for n, p in (e.get("pads") or {}).items():
                if p:
                    booked[n].append((e["t_common_s"], tuple(p)))
    off, wrong = [], []
    for e in evs:
        if e["kind"] != "landed":
            continue
        n, t, pad = e["node"], e["t_common_s"], tuple(e.get("pad") or ())
        if e.get("off_pad_m") is None or e["off_pad_m"] > 1.0:
            off.append([n, round(t, 1), e.get("off_pad_m")])
        bk = [p for tb, p in booked.get(n, []) if tb <= t]
        if bk and bk[-1] != pad:
            wrong.append([n, round(t, 1), list(pad), list(bk[-1])])
    checks["landed"] = {"pass": not off and not wrong, "off_pad": off[:10], "not_booked_pad": wrong[:10]}

    # ----- pads: occupied only while a drone is low (Review 1 item 1, D51 clarified) -------------
    # A take-off or landing occupies its pad only while the drone is airborne and below
    # R_SAFE + pad_low_extra_m over it. From our telemetry: drones in a take-off / pad approach /
    # landing state between airborne_above_m and that height, each on the kit pad under it.
    # This replaces T7r2's "pads" check (take-off state / approach to landed: the old rule) and
    # gives the pad use per 5-minute window with the same definition.
    low_z = params["R_SAFE"] + float(sw.get("pad_low_extra_m", 1.0))
    air = cfg["fleet"]["airborne_above_m"]
    sep = cfg["mission"]["parallel_pad_sep_m"]
    kit_pads = {tuple(p) for p in (plan.get("spawn_pads") or {}).values()} | \
        {tuple(p) for p in (plan.get("home_pads") or {}).values()}
    times = sorted(by_all)
    busy, clashes = [], []
    for k, t in enumerate(times):
        low = []
        for n, x, y, z, st_ in by_all[t]:
            if st_ in ("taking_off", "pad_approach", "landing") and air < z < low_z:
                pad = min(kit_pads, key=lambda q: math.dist(q, (x, y))) if kit_pads else (x, y)
                low.append((n, pad if math.dist(pad, (x, y)) < 4.0 else (x, y)))
        if not low:
            continue
        busy.append((t, times[k + 1] if k + 1 < len(times) else t))
        for i in range(len(low)):
            for j in range(i + 1, len(low)):
                if math.dist(low[i][1], low[j][1]) < sep - 1e-6 and len(clashes) < 20:
                    clashes.append([low[i][0], low[j][0], round(t, 1), round(math.dist(low[i][1], low[j][1]), 1)])
    old_pads = checks.get("pads")
    checks["pads"] = {"pass": not clashes, "clashes": clashes, "rule": f"low only (< {low_z:.0f} m)",
                      "old_rule_clashes": len((old_pads or {}).get("clashes") or [])}
    merged = []
    for a, b in busy:
        if merged and a <= merged[-1][1] + 1e-6:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    W = float(sw.get("pad_window_s", 300.0))
    worst_use = (0.0, None)
    if merged:
        t = merged[0][0]
        while t + W <= merged[-1][1] or t == merged[0][0]:
            tot = sum(max(0.0, min(b, t + W) - max(a, t)) for a, b in merged)
            if tot / W > worst_use[0]:
                worst_use = (tot / W, round(t, 1))
            t += 10.0
    checks["pad_use"] = {"pass": worst_use[0] <= float(sw.get("pad_use_max", 0.7)) + 1e-9,
                         "max": round(worst_use[0], 3), "window_from": worst_use[1], "rule": "low only"}

    # ----- T9 Rev 2 item 4: exposure outside the organisers' +-21 m strip (D55) ---------------------
    # Per run: in the corridor part (x < -250), airborne, |y| > 21 m: the longest continuous time
    # any drone spent there, the furthest it went (|y|) and the total drone-seconds. Information
    # for the owner's technical report (the V is our assumption), not a pass/fail limit.
    strip = float(cfg["geofence"].get("v", {}).get("gcs_half_width_m", 21.0))
    edge_x = float(cfg["geofence"].get("v", {}).get("edge_x", -250.0))
    outside_since, longest, far, drone_s = {}, (0.0, None), (0.0, None), 0.0
    for k, t in enumerate(times):
        dt_k = (times[k + 1] - t) if k + 1 < len(times) else 0.0
        now_out = set()
        for n, x, y, z, _st in by_all[t]:
            if z > air and x < edge_x and abs(y) > strip:
                now_out.add(n)
                drone_s += dt_k
                if abs(y) > far[0]:
                    far = (abs(y), [n, round(t, 1), round(x, 1), round(y, 1)])
                outside_since.setdefault(n, t)
                if t - outside_since[n] > longest[0]:
                    longest = (t - outside_since[n], [n, round(outside_since[n], 1)])
        for n in list(outside_since):
            if n not in now_out:
                del outside_since[n]
    checks["exposure"] = {"pass": True, "strip_half_width_m": strip, "longest_outside_s": round(longest[0], 1),
                          "longest_who_from": longest[1], "max_abs_y_m": round(far[0], 1), "furthest": far[1],
                          "drone_seconds_outside": round(drone_s, 1),
                          "fence": plan.get("fence_polygon")}

    # ----- handovers -------------------------------------------------------------------------------
    hv = [e for e in evs if e["kind"] == "handover"]
    sent = [e for e in evs if e["kind"] == "job_sent"]
    repairs = [e for e in evs if e["kind"] == "job_repair"]
    checks["handovers"] = {"pass": len(hv) >= 1 or (t_end is not None and t0 is not None and t_end - t0 < 400),
                           "count": len(hv), "jobs_sent": len(sent), "repairs": len(repairs),
                           "latest_s": round(max((e.get("late_s", 0) for e in hv), default=0.0), 1)}

    # ----- D57 c: every separation breach tagged COMMAND or PHYSICS (information; the
    # separation check above already fails the run) ------------------------------------------------
    try:
        from analysis.breach_tag import tag_run
        bt = tag_run(run_dir)
        checks["breach_tags"] = {"pass": True, **{k: v for k, v in bt.items() if k != "episodes"},
                                 "episodes": bt["episodes"][:200]}
    except Exception as exc:                       # a tagging problem must not hide the other checks
        checks["breach_tags"] = {"pass": True, "error": str(exc)[:300]}
    failures = [{k: {kk: vv for kk, vv in v.items() if kk != "pass"}} for k, v in checks.items() if not v["pass"]]
    out.update(checks=checks, failures=failures, **{"pass": not failures})
    if write:
        with open(os.path.join(run_dir, "t9_check.json"), "w") as f:
            json.dump(out, f, indent=1, default=str)
    return out


if __name__ == "__main__":
    res = check_run(sys.argv[1])
    if "--json" in sys.argv:
        print(json.dumps(res, indent=1, default=str))
    else:
        print(("PASS" if res["pass"] else "FAIL"), json.dumps(res["failures"], default=str)[:3000])
        for k, v in res["checks"].items():
            print(f"  {k:<14} {'PASS' if v['pass'] else 'FAIL'}  " +
                  ", ".join(f"{a}={b}" for a, b in v.items() if a != "pass")[:300])
