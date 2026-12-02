#!/usr/bin/env python3
"""
make_scenario.py - T11 part A: a test scenario made from the kit's OWN shipped scenario
(uavsim/scenarios/forest_rescue.yaml: its world, GCS pose, targets, spawn spacing), with only
the name, the fleet (type and count), headless Gazebo and the 'subprocess' supervisor changed.
Made at run time so that a kit update (the 1 km world) is picked up. We never edit the kit's file.

    python3 tools/t11/make_scenario.py NAME TYPE COUNT   -> mission/scenarios/NAME.yaml
"""
import os
import sys

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def main(name, typ, count):
    sc = yaml.safe_load(open(os.path.join(REPO, "uavsim/scenarios/forest_rescue.yaml")))
    sc["name"] = name
    sc["fleet"] = [{"type": typ, "count": int(count)}]
    sc["supervisor"] = "subprocess"
    sc["gazebo"]["headless"] = True
    out = os.path.join(REPO, "mission/scenarios", name + ".yaml")
    with open(out, "w") as f:
        f.write(f"# T11 part A (tools/t11/make_scenario.py): the kit's forest_rescue.yaml with {count} x {typ},\n"
                f"# headless, supervisor subprocess. Made at run time; do not edit.\n")
        yaml.safe_dump(sc, f, sort_keys=False)
    print(out)


if __name__ == "__main__":
    main(*sys.argv[1:4])
