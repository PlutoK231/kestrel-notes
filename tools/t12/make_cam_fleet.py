#!/usr/bin/env python3
"""
make_cam_fleet.py - T12 Review 5: the scenario of the 1 km two-sortie CAMERA mission: the 4K camera
(iris_gimbal_4k) on the surveyors and a camera-free drone on the relays and the spare (a relay never
looks for markers). Roles follow the pad index, so the fleet is one entry per drone, in pad order.

    python3 tools/t12/make_cam_fleet.py OUT.yaml 0,4,6,10,12,16,2
        OUT.yaml from mission/scenarios/t12_two_sortie.yaml; the listed indices get the camera-free drone
The run script checks the plan against this before anything flies (it must not be trusted from here).
"""
import sys

import yaml

out, nocam = sys.argv[1], {int(x) for x in sys.argv[2].split(",")}
sc = yaml.safe_load(open("mission/scenarios/t12_two_sortie.yaml"))
n = sum(int(e.get("count", 1)) for e in sc["fleet"])
sc["name"] = "t12_two_sortie_cam4k"
sc["fleet"] = [{"type": "lab_iris_gimbal_nocam" if i in nocam else "iris_gimbal_4k", "count": 1} for i in range(n)]
with open(out, "w") as f:
    f.write("# made by tools/t12/make_cam_fleet.py: 4K camera on the surveyors, camera-free relays and spare\n")
    yaml.safe_dump(sc, f, sort_keys=False)
print(out, n, "drones;", n - len(nocam), "with the 4K camera")
