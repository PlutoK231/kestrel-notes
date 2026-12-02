#!/usr/bin/env python3
"""fence_probe.py - T9 Rev 2 analysis helper (pre-flight planner model only; no simulator, no
ground truth). Replays ONE search variant like mission/tools/t9_why.py and, every time a relay
handover is refused with "relay side point outside the fence", prints how deep inside the fence
the RELAY'S OWN PLACE is over the check window and the deepest side point any angle reaches.

    bash tools/t9loop/py.sh tools/t9loop/fence_probe.py --margin 6 --gap 40 --seed 17 [--set K=V ...]
"""
import argparse
import numpy as np

from mission.settings import load_config, load_params
from mission.run import apply_overrides
from mission.tools.t6a_dry_run import kit_manifest


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--margin", type=float, default=None)
    ap.add_argument("--spares", type=int, default=11)
    ap.add_argument("--gap", type=float, default=45.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    a = ap.parse_args()
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    apply_overrides(cfg, a.set)
    if a.margin is not None:
        cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=a.margin)
    from mission.swaps import apply_inflight_layers
    apply_inflight_layers(cfg)
    from mission import swap_plan
    orig = swap_plan.SwapPlanner._build
    seen = set()

    def build(self, p, H, *args, **kw):
        out = orig(self, p, H, *args, **kw)
        if out is None and getattr(self, "_why", "") == "relay side point outside the fence":
            key = (p[1], round(H))
            if key not in seen:
                seen.add(key)
                sc, g, fence = self.sc, self.grid, self.plan.fence
                T_down = (sc.out_alt - sc.alt) / sc.descent + sc.settle
                join_t = H - sc.handover_s - T_down
                ts = np.arange(join_t - 5.0, self.relay_slide_t(H) + 1e-6, 2.0)
                place_d = [fence.depth(*map(float, self.relay_place(g.i(t), p[1])[:2])) for t in ts]
                best = []
                for deg in sc.relay_side_angles:
                    for sg in (1.0, -1.0):
                        best.append((min(fence.depth(*map(float, self.relay_side_xy(g.i(t), p[1], sg, deg)))
                                         for t in ts), deg, sg))
                best.sort(reverse=True)
                P = self.relay_place(g.i(join_t), p[1])
                print(f"FENCE relay {p[1]} H={H:.0f} place=({P[0]:.0f},{P[1]:.0f}) place depth min {min(place_d):.1f} "
                      f"max {max(place_d):.1f}; best side min depth {best[0][0]:.1f} (deg {best[0][1]:.0f}, "
                      f"sign {best[0][2]:+.0f}); need {sc.relay_fence_m}", flush=True)
        return out
    swap_plan.SwapPlanner._build = build
    ok, n, g, s, why, data = swap_plan._attempt((cfg, load_params(cfg["params_file"]), kit_manifest(24),
                                                 0.0, a.spares, a.gap, a.seed))
    print("RESULT", ok, len(data["jobs"]), why)


if __name__ == "__main__":
    main()
