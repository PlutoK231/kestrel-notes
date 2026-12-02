#!/usr/bin/env python3
"""
make_inflight_scenario.py - T12 Review 5b (Dev 1): the scenario of the 1 km IN-FLIGHT mission.

    python3 tools/t12/make_inflight_scenario.py OUT.yaml [--camera-off]

From mission/scenarios/t12_pads30.yaml (Dev 3's, the kit's own forest_rescue with the pad
setting): the fleet and the pads of the config entry `inflight_1km` (mission.yaml `entries`):
  * pads: the entry's layout from mission/config/pads.yaml (pads30_inflight3: 3 x 10, 12 m);
  * fleet: fleet.max_drones.inflight drones (30). The first ones carry the 4K camera
    (iris_gimbal_4k); the last conductor.camera_free_last (10) are camera-free
    (lab_iris_gimbal_nocam): they only ever work as relays (T12-38). In an in-flight mission any
    camera drone may end up on a lane, so every drone that can relieve a surveyor has the camera.
  * --camera-off: every drone camera-free (a quick check of the flying only; run it with
    --set conductor.camera_by_type=false, or no drone may take a lane).
"""
import sys

import yaml

out = sys.argv[1]
cam_off = "--camera-off" in sys.argv
cfg = yaml.safe_load(open("mission/config/mission.yaml"))
ent = cfg["entries"]["inflight_1km"]
sets = dict(s.split("=", 1) for s in ent["set"])
n = int(cfg["fleet"]["max_drones"]["inflight"])
k = int(sets.get("conductor.camera_free_last", 0))
lay = yaml.safe_load(open("mission/config/pads.yaml"))["layouts"][ent["pads"]]
sc = yaml.safe_load(open("mission/scenarios/t12_pads30.yaml"))
sc["name"] = "t12_inflight_nocam" if cam_off else "t12_inflight_cam4k"
sc["fleet"] = [{"type": "lab_iris_gimbal_nocam", "count": n}] if cam_off else \
    [{"type": "iris_gimbal_4k", "count": n - k}, {"type": "lab_iris_gimbal_nocam", "count": k}]
sc.setdefault("spawn", {})["pads"] = dict(lay)
sc["gazebo"]["headless"] = True
with open(out, "w") as f:
    f.write("# made by tools/t12/make_inflight_scenario.py from the config entry inflight_1km; do not edit\n")
    yaml.safe_dump(sc, f, sort_keys=False)
print(out, n, "drones;", 0 if cam_off else n - k, "with the 4K camera; pads", ent["pads"], lay)
