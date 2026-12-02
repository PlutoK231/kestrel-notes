#!/usr/bin/env python3
"""
chain_probe.py - T9: where the relay chain is (planner model) at given sim times, with each relay's
fence depth, the spacing between neighbours and the fence depth of every beside waiting point
(each side, each angle of swaps.relay_side_angles_deg). Pre-flight only (planner model, no sim).

    bash tools/t9loop/py.sh tools/t9loop/chain_probe.py --t 1246 1139 [--set KEY=VALUE ...]

Built for the rev2_nb trace (relay 1 at ~1246 s: every waiting point outside the fence or on a
neighbour) - it does NOT build a schedule, only the planner's fixed parts (line + relay places).
"""
import argparse
import math

import numpy as np

from mission.run import apply_overrides
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import kit_manifest


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--t", type=float, nargs="+", required=True, help="sim times (s)")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    a = ap.parse_args()
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    apply_overrides(cfg, a.set)
    from mission.swaps import apply_inflight_layers, side_offset_vec
    apply_inflight_layers(cfg)
    from mission import swap_plan
    from mission.mission_plan import _kit_grid, plan_mission
    params = load_params(cfg["params_file"])
    manifest = kit_manifest(24)
    plan = plan_mission(cfg, params, manifest)
    tl = plan.sorties["timeline"]
    takeoff = {n: t for n, t in tl["s1"]["takeoff_rel"].items()}
    t0 = tl["s1"]["start_rel"]
    end_t = float(cfg["mission"]["last_marker_s"]) + tl["cycle_s"]
    roster = {"surveyor": {}, "relay": {}}
    for n, (k, i) in plan.roles.items():
        roster[k][i] = n
    sp = swap_plan.SwapPlanner(plan, cfg, params, roster, takeoff, {}, t0, end_t, _kit_grid(manifest),
                               busy_until=0.0, failure_spares=[])
    fence = plan.fence
    sc = sp.sc
    keys = sorted(sp.roster["relay"])
    print(f"GCS {plan.gcs_xyz}  x_near {plan.x_near}  side {sc.relay_side_m} m  fence margin {sc.relay_fence_m} m")
    for t in a.t:
        i = sp.grid.i(t)
        P = sp.rel[len(keys)][i]
        print(f"t={t:.0f}  line y {sp.ly[i]:.0f}")
        for j, k in enumerate(keys):
            x, y = P[j]
            nb = min([math.dist(P[j], P[m]) for m in range(len(keys)) if m != j] or [math.inf])
            sides = []
            for deg in sc.relay_side_angles:
                for sgn in (1.0, -1.0):
                    q = sp.relay_side_xy(i, k, sgn, deg)
                    sides.append(f"{'+' if sgn > 0 else '-'}{deg:.0f}:{fence.depth(float(q[0]), float(q[1])):.0f}")
            print(f"  relay {k} ({x:7.1f},{y:7.1f}) depth {fence.depth(float(x), float(y)):5.1f}  "
                  f"nearest relay {nb:5.1f} m  side depths {' '.join(sides)}")
            # the planner's own check (_build): t = H, the side point from the descent - 5 s to the slide
            T_down = (sc.out_alt - sc.alt) / sc.descent + sc.settle
            join_t = t - sc.handover_s - T_down
            worst = []
            for deg in sc.relay_side_angles:
                for sgn in (1.0, -1.0):
                    d = min(fence.depth(*map(float, sp.relay_side_xy(sp.grid.i(tt), k, sgn, deg)))
                            for tt in np.arange(join_t - 5.0, sp.relay_slide_t(t) + 1e-6, 2.0))
                    worst.append(f"{'+' if sgn > 0 else '-'}{deg:.0f}:{d:.0f}")
            print(f"      as H: window {join_t - 5:.0f}..{sp.relay_slide_t(t):.0f} s, worst depths {' '.join(worst)}")


if __name__ == "__main__":
    main()
