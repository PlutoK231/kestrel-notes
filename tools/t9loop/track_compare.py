#!/usr/bin/env python3
"""
track_compare.py - T9-83 diagnostics (after a run only): the PLANNER's flight of some drones
next to what they really flew in a run, at the same moments.

The planner's flights are rebuilt from the saved schedule (as verify_plan.py does). Planned time
t is compared with run time t + shift, shift = the run's real START - the plan's START (read from
the run's "schedule_shift" event with from_start=True).

    bash tools/t9loop/py.sh tools/t9loop/track_compare.py <ok_*.json> <run folder> <t_from_plan> <t_to_plan> \
        <drone suffix> [<drone suffix> ...]        e.g. ... 450 520 10 22 17
"""
import sys
sys.path.insert(0, ".")
import csv
import json
import math

from mission.run import apply_overrides
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import kit_manifest
from mission.swap_plan import SwapPlanner, Job
from mission.swaps import apply_inflight_layers
from mission.mission_plan import _kit_grid, plan_mission


def planner_for(path):
    args = json.load(open(path.rsplit("/", 1)[0] + "/search_args.json"))
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    sets = [a for i, a in enumerate(args["argv"]) if i and args["argv"][i - 1] == "--set"]
    apply_overrides(cfg, sets)
    m = [a for i, a in enumerate(args["argv"]) if i and args["argv"][i - 1] == "--margin"]
    if m:
        cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=float(m[0]))
    apply_inflight_layers(cfg)
    params = load_params(cfg["params_file"])
    manifest = kit_manifest(24)
    data = json.load(open(path))
    plan = plan_mission(cfg, params, manifest)
    sw = cfg.get("swaps", {})
    roster = {"surveyor": {}, "relay": {}}
    for n, (k, i) in plan.roles.items():
        roster[k][i] = n
    takeoff = {n: float(t) for n, t in data["takeoff"].items()}
    spares = {n: ("surveyor", tuple(p)) for n, p in data["spares"].items()}
    sp = SwapPlanner(plan, cfg, params, roster, takeoff, spares, float(data["t0"]), float(data["end_t"]),
                     _kit_grid(manifest), busy_until=max(takeoff.values()) + float(sw.get("after_launch_s", 30.0)),
                     failure_spares=[])
    jobs = []
    for r in data["jobs"]:
        r = dict(r)
        r["pad_from"], r["land_pad"] = tuple(r["pad_from"]), tuple(r["land_pad"])
        jobs.append(Job(**r))
    sp.verify(jobs)
    return sp


def main():
    path, run, t_a, t_b = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
    want = ["ardupilot_iris_gimbal_" + s.lstrip("_") for s in sys.argv[5:]]
    sp = planner_for(path)
    g = sp.grid
    shift = None
    for line in open(f"{run}/events.jsonl"):
        e = json.loads(line)
        if e["kind"] == "schedule_shift" and e.get("from_start"):
            shift = e["shift_s"]
    print("shift", shift)
    real = {}                                      # name -> [(t, x, y, z, state)]
    for r in csv.DictReader(open(f"{run}/telemetry.csv")):
        if r["drone"] in want:
            real.setdefault(r["drone"], []).append((float(r["t_common_s"]), float(r["x"]), float(r["y"]),
                                                    float(r["z"]), r["state"]))

    def real_at(n, t):
        rows = real.get(n, [])
        best = min(rows, key=lambda q: abs(q[0] - t)) if rows else None
        return best if best and abs(best[0] - t) < 0.6 else None

    def plan_at(n, t):
        i = g.i(t)
        for tr in sp.last_tracks:
            if tr.name == n and tr.i0 <= i < tr.i1:
                x, y, z = tr.xyz[i - tr.i0]
                return tr.what, float(x), float(y), float(z)
        return None

    t = t_a
    while t <= t_b + 1e-9:
        cols = [f"{t:6.0f}"]
        for n in want:
            p, q = plan_at(n, t), real_at(n, t + shift)
            ps = f"P({p[1]:6.0f},{p[2]:5.0f},{p[3]:3.0f})" if p else "P(        -       )"
            qs = f"R({q[1]:6.0f},{q[2]:5.0f},{q[3]:3.0f} {q[4][:10]:10})" if q else "R(-)"
            d = f"{math.dist(p[1:], q[1:4]):5.0f}" if p and q else "    -"
            cols.append(f"{n[-2:]}: {ps} {qs} off {d}")
        print(" | ".join(cols))
        t += 4.0


if __name__ == "__main__":
    main()
