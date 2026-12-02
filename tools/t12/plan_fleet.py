#!/usr/bin/env python3
"""
plan_fleet.py - T12 Review 5 items 2 and 4 (Dev 2): the scenario that test/params.yaml ACTUALLY needs.

The shipped camera scenario (mission/scenarios/t12_two_sortie_cam4k.yaml) is the plan for the default
R_SAFE 20 / R_COMM 100 / T_MAX 20: 18 drones, the 4K camera on the 11 surveyors. With other values the
planner flies another plan (T12-33: degrade, don't refuse; e.g. T_MAX 15 -> 7 lanes, 14 drones), so
the organisers' run would spawn the wrong fleet. This script plans from the config and test/params.yaml
exactly as the mission will (the kit's pad layout for the 24-drone limit, then for the plan's own
size), and writes the scenario for it:
  * cameras: one fleet entry per drone in pad order, iris_gimbal_4k on surveyor pads, the camera-free
    lab_iris_gimbal_nocam on relay and spare pads (roles follow the pad index; the mission's pre-flight
    gate tools/t12/preflight_cam.py checks it again against the simulator's real manifest);
  * --no-cameras: the plain scenario with the plan's drone count.

    python3 tools/t12/plan_fleet.py OUT.yaml [--no-cameras] [--params FILE]   (default test/params.yaml)

Prints the planner's choice (the timeline's PLAN line). Reads no simulator or ground truth.
"""
import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from mission.mission_plan import plan_mission                 # noqa: E402
from mission.settings import load_config, load_params         # noqa: E402
from mission.tools.t6a_dry_run import kit_manifest            # noqa: E402

BASE = "mission/scenarios/t12_two_sortie.yaml"


def main(out, cameras, params_file=None):
    cfg = load_config()
    params = load_params(params_file or cfg["params_file"])
    limit = int(((cfg.get("fleet") or {}).get("max_drones") or {}).get(cfg["mission"].get("mode", "two_sortie"), 24))
    p = plan_mission(cfg, params, kit_manifest(limit))
    n = len(p.roles) + len(p.spares)
    p = plan_mission(cfg, params, kit_manifest(n))             # as the mission plans on n pads
    idx = lambda name: int(name.rsplit("_", 1)[1])            # noqa: E731  (pad index = name index)
    nocam = {idx(nm) for nm, (role, _i) in p.roles.items() if role != "surveyor"} | {idx(nm) for nm in p.spares}
    sc = yaml.safe_load(open(BASE))
    if cameras:
        sc["name"] = "t12_two_sortie_cam4k_plan"
        sc["fleet"] = [{"type": "lab_iris_gimbal_nocam" if i in nocam else "iris_gimbal_4k", "count": 1}
                       for i in range(n)]
    else:
        sc["name"] = "t12_two_sortie_plan"
        sc["fleet"] = [{"type": sc["fleet"][0]["type"], "count": n}]
    with open(out, "w") as f:
        f.write(f"# made by tools/t12/plan_fleet.py from test/params.yaml ({params}); do not edit\n")
        yaml.safe_dump(sc, f, sort_keys=False)
    tl = p.sorties["timeline"] if p.sorties else {}
    print(f"PLAN: {tl.get('choice', '')}")
    print(f"{out}: {n} drones, {n - len(nocam)} surveyors" + (" with the 4K camera" if cameras else ""))


if __name__ == "__main__":
    a = sys.argv[2:]
    main(sys.argv[1], "--no-cameras" not in a, a[a.index("--params") + 1] if "--params" in a else None)
