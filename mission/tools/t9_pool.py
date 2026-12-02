"""t9_pool.py - T9 Rev 2 helper: run ONE planner attempt and print its handovers as a spare-pool
timeline (launch, handover, landing, ready again), to see whether a failure is a capacity limit
(no spare ready in time) or a clash. Pre-flight model only (no simulator, no ground truth).

    bash tools/t9loop/py.sh -m mission.tools.t9_pool --seed 3 --gap 45 [--set KEY=VALUE ...]
"""
import argparse

from mission.run import apply_overrides
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import kit_manifest


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--gap", type=float, default=45.0)
    ap.add_argument("--spares", type=int, default=11)
    ap.add_argument("--set", action="append", default=[])
    a = ap.parse_args()
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    apply_overrides(cfg, a.set)
    from mission.swaps import apply_inflight_layers
    apply_inflight_layers(cfg)
    params = load_params(cfg["params_file"])
    from mission.swap_plan import _attempt
    ok, n, g, s, why, data = _attempt((cfg, params, kit_manifest(24), 0.0, a.spares, a.gap, a.seed))
    print("result:", "OK" if ok else why)
    rows = sorted(data["jobs"], key=lambda r: r["handover_t"])
    print(f"{'pos':>14} {'spare':>6} {'launch':>7} {'H':>6} {'tired':>6} {'land':>6} {'ready':>6} {'sortie':>6}")
    for r in rows:
        sortie = r["handover_t"] - r.get("tired_takeoff_t", float("nan"))
        print(f"{r['kind'][:5] + ' ' + str(r['pos']):>14} {r['spare'][-2:]:>6} {r['launch_t']:7.0f} {r['handover_t']:6.0f} "
              f"{r['tired'][-2:]:>6} {r['land_t']:6.0f} {r['ready_t']:6.0f} {sortie:6.0f}")


if __name__ == "__main__":
    main()
