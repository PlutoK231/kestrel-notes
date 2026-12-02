"""preflight_cam.py - plans with the simulator's real manifest and checks that every surveyor carries the
4K camera and no relay or spare does. Exit 0 = fly. (Nothing here flies a drone.)"""
import sys

from mission.fleet import load_manifest
from mission.mission_plan import plan_mission
from mission.settings import load_config, load_params
from mission.world import apply_world

cfg = load_config()
man = load_manifest(cfg["manifest"])
cfg = apply_world(cfg, man)
plan = plan_mission(cfg, load_params(cfg["params_file"]), man)
typ = {v["name"]: v["type"] for v in man["vehicles"]}
bad = []
for n, (role, i) in sorted(plan.roles.items(), key=lambda x: str(x[1])):
    ok = (typ[n] == "iris_gimbal_4k") == (role == "surveyor")
    print(f"{n:28s} {role} {i}: {typ[n]}{'' if ok else '   <-- WRONG'}")
    if not ok:
        bad.append(n)
for n in plan.spares:
    print(f"{n:28s} spare: {typ[n]}{'' if typ[n] != 'iris_gimbal_4k' else '   <-- WRONG (a spare replaces a relay)'}")
    if typ[n] == "iris_gimbal_4k":
        bad.append(n)
n_s = sum(1 for r, _ in plan.roles.values() if r == "surveyor")
print(f"{n_s} surveyors, survey height {cfg['survey_alt_m']} m, lanes {len(plan.lane_x)}, hfov {cfg['camera_hfov_rad']}; {len(bad)} wrong")
sys.exit(1 if bad or n_s != 11 or float(cfg["survey_alt_m"]) != 50.0 else 0)
