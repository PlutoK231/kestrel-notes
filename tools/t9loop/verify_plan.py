#!/usr/bin/env python3
"""
verify_plan.py - T9-81: the independent check of a saved complete schedule (ok_*.json of a
schedule search): rebuild every flight from the recorded times, no search, and run every
check. Uses the --set values and margin recorded in the search's search_args.json.

    bash tools/t9loop/py.sh tools/t9loop/verify_plan.py runs/swap_plans/<search>/ok_11_50_106.json
"""
import sys
sys.path.insert(0, ".")
import json, sys
from mission.run import apply_overrides
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import kit_manifest
from mission.swap_plan import verify_saved
path = sys.argv[1]
args = json.load(open(path.rsplit("/", 1)[0] + "/search_args.json"))
cfg = load_config(); cfg["mission"] = dict(cfg["mission"], mode="inflight")
sets = [a for i, a in enumerate(args["argv"]) if i and args["argv"][i - 1] == "--set"]
apply_overrides(cfg, sets)
m = [a for i, a in enumerate(args["argv"]) if i and args["argv"][i - 1] == "--margin"]
if m:
    cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=float(m[0]))
from mission.swaps import apply_inflight_layers; apply_inflight_layers(cfg)
params = load_params(cfg["params_file"])
v = verify_saved(json.load(open(path)), cfg, params, kit_manifest(24))
print({k: x.get("pass") for k, x in v.items()}); print("sep", v.get("separation"))
