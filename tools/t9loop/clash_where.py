#!/usr/bin/env python3
"""
clash_where.py - T9 Rev 2 diagnostics (planner model only; no simulator, no ground truth).

Replays schedule-search variants and records WHERE every refused handover's separation
near-miss happens: the two drones' x, y, height and track kind (spare / tired / slot = a
working drone) at the moment of closest approach. Prints a tally by zone so we can see whether
the clashes are near the GCS pads, in the V corridor, or over the search area.

    bash tools/t9loop/py.sh tools/t9loop/clash_where.py --margin 4 --gap 40 --seeds 0-5 [--set K=V ...]
"""

import argparse
import collections
import sys

sys.path.insert(0, ".")

from mission.run import apply_overrides                       # noqa: E402
from mission.settings import load_config, load_params         # noqa: E402
from mission.tools.t6a_dry_run import kit_manifest            # noqa: E402


def zone(x, y):
    """Coarse zone of a point (x east, y north; the corridor runs west from x = -250)."""
    if x < -330:
        return "gcs/pads"
    if x < -250:
        return "V corridor"
    if x < -200:
        return "forest edge"
    return "search area"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--margin", type=float, default=4.0)
    ap.add_argument("--spares", type=int, default=11)
    ap.add_argument("--gap", type=float, default=40.0)
    ap.add_argument("--seeds", default="0-3")
    ap.add_argument("--set", action="append", default=[])
    a = ap.parse_args()
    lo, _, hi = a.seeds.partition("-")
    seeds = range(int(lo), int(hi or lo) + 1)
    from mission import swap_plan
    from mission.swaps import apply_inflight_layers
    rec = []
    orig = swap_plan.SwapPlanner.check_tracks

    def spy(self, new, windows, skips, against):
        d, where = orig(self, new, windows, skips, against)
        if where is not None and d < self.sc.r_safe + self.sc.margin_m and where[2] is not None:
            t = where[2]
            i = self.grid.i(t)
            pts = []
            for tr in list(new) + list(against):
                if tr.name in where[:2] and tr.i0 <= i < tr.i1:
                    x, y, z = tr.xyz[i - tr.i0]
                    pts.append((tr.name, tr.what, round(float(x)), round(float(y)), round(float(z))))
            rec.append((round(d, 1), where, pts))
        return d, where
    swap_plan.SwapPlanner.check_tracks = spy
    tally = collections.Counter()
    for s in seeds:
        cfg = load_config()
        cfg["mission"] = dict(cfg["mission"], mode="inflight")
        apply_overrides(cfg, a.set)
        cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=a.margin)
        apply_inflight_layers(cfg)
        rec.clear()
        ok, n, *_ = swap_plan._attempt((cfg, load_params(cfg["params_file"]), kit_manifest(24),
                                        0.0, a.spares, a.gap, s))
        for d, where, pts in rec:
            kinds = "+".join(sorted(p[1] for p in pts)) + ("+slot" if str(where[1]).startswith("slot") else "")
            zs = sorted({zone(p[2], p[3]) for p in pts}) or ["?"]
            tally[(zs[0], kinds)] += 1
        print(f"seed {s}: ok={ok} jobs={n} refusals={len(rec)}")
        for d, where, pts in rec[:8]:
            print("   ", d, where, pts)
    print("\nTALLY (zone of the new track, kinds):")
    for k, v in tally.most_common():
        print(f"  {v:5d}  {k}")


if __name__ == "__main__":
    main()
