#!/usr/bin/env python3
"""
t9_why.py - T9 Rev 2: replay ONE schedule-search variant with the planner's debug trace on,
to see why a handover could not be placed (the search table keeps only the last reason).

    python3 -m mission.tools.t9_why --margin 6 --spares 11 --gap 45 --seed 85 [--set KEY=VALUE ...]

Prints every handover tried ("try1" = first round) with the reason per spare, then the result.
Pre-flight only (planner model; no simulator, no ground truth).
"""

import argparse

from mission.run import apply_overrides
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import kit_manifest


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--margin", type=float, default=None)
    ap.add_argument("--spares", type=int, default=11)
    ap.add_argument("--gap", type=float, default=45.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    ap.add_argument("--radio", action="store_true",
                    help="for a radio cut-off: print where the cut-off drone is and its nearest airborne drone")
    a = ap.parse_args()
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    apply_overrides(cfg, a.set)
    if a.margin is not None:
        cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=a.margin)
    from mission.swaps import apply_inflight_layers
    apply_inflight_layers(cfg)
    from mission import swap_plan
    swap_plan.SwapPlanner.debug = True            # (class attribute: the planner prints its tries)
    seen = {}
    if a.radio:
        orig = swap_plan.SwapPlanner.full_check

        def keep(self, jobs):                     # (keep the planner to look at its tracks after)
            seen["sp"] = self
            return orig(self, jobs)
        swap_plan.SwapPlanner.full_check = keep
    ok, n, g, s, why, data = swap_plan._attempt((cfg, load_params(cfg["params_file"]), kit_manifest(24),
                                                 0.0, a.spares, a.gap, a.seed))
    for j in data["jobs"]:
        print("JOB", {k: j.get(k) for k in ("num", "kind", "pos", "handover_t", "spare", "tired", "side_m", "side_deg", "launch_t",
                                            "land_t", "ready_t") if k in j})
    print("RESULT", ok, len(data["jobs"]), why)
    if a.radio and "sp" in seen and isinstance(why, dict) and "radio" in why:
        radio_detail(seen["sp"], why["radio"]["cut_off"])


def radio_detail(sp, cut_off):
    """Where each cut-off drone was (planner model) and how far the nearest airborne drone / GCS was."""
    import numpy as np
    g = sp.grid
    i0, i1 = g.i(sp.t0), g.n
    W = sp.workers(i0, i1, sp.last_windows, sp.last_skips)
    cols, names = [W], [f"slot{j}" for j in range(W.shape[1])]
    for tr in sp.last_tracks:
        cols.append(sp._track_slice(tr, i0, i1)[:, None, :])
        names.append(f"{tr.name}:{tr.what}")
    A = np.concatenate(cols, axis=1)
    gcs = np.array(sp.plan.gcs_xyz, float)
    for t, miss in cut_off:
        ti = g.i(t) - i0
        for m in miss:
            k = names.index(m)
            p = A[ti, k]
            d = np.linalg.norm(A[ti] - p, axis=1)
            air = (A[ti, :, 2] > sp.air) & ~np.isnan(A[ti, :, 2])
            d[~air] = np.inf
            d[k] = np.inf
            j = int(np.argmin(d))
            print(f"CUT t={t} {m} at ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f}); GCS {np.linalg.norm(p - gcs):.0f} m; "
                  f"nearest {names[j]} {d[j]:.0f} m at ({A[ti, j, 0]:.0f}, {A[ti, j, 1]:.0f}, {A[ti, j, 2]:.0f})")


if __name__ == "__main__":
    main()
