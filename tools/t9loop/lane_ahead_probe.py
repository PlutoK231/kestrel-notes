"""T9-99 probe: rebuild a saved schedule and list every relay job whose spare is in a lane's
strip ahead of that lane's surveyor (planner model only; no simulator, no ground truth).

Usage: bash tools/t9loop/py.sh tools/t9loop/lane_ahead_probe.py <ok_*.json> [clear_m] [KEY=VALUE ...]
"""
import json
import sys

from mission.run import apply_overrides
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import kit_manifest
from mission import swap_plan

path = sys.argv[1]
clear = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
data = json.load(open(path))
cfg = load_config()
cfg["mission"] = dict(cfg["mission"], mode="inflight")
apply_overrides(cfg, sys.argv[3:])
cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=swap_plan.schedule_margin(path, data), lane_ahead_clear_m=clear)
from mission.swaps import apply_inflight_layers
apply_inflight_layers(cfg)
seen = {}
orig = swap_plan.SwapPlanner.full_check


def keep(self, jobs):
    seen["sp"] = self
    return orig(self, jobs)


swap_plan.SwapPlanner.full_check = keep
out = swap_plan.verify_saved(data, cfg, load_params(cfg["params_file"]), kit_manifest(24))
print("lane_ahead:", out.get("lane_ahead"))
sp = seen["sp"]
for j in sorted(data["jobs"], key=lambda r: r["handover_t"]):
    if j["kind"] != "relay":
        continue
    trs = [t for t in sp.last_tracks if t.name == j["spare"] and getattr(t, "job_kind", None) == "relay"
           and t.i0 <= sp.grid.i(j["handover_t"]) < t.i1]
    la = sp.tracks_lane_ahead(trs)
    print("job %2d relay %d H %.0f spare %s side %s deg %s -> %s" % (
        j["num"], j["pos"], j["handover_t"], j["spare"][-2:], j.get("side_m"), j.get("side_deg"), la))

# The relay places themselves (standard chain): how close ahead of a surveyor in its strip?
import numpy as np  # noqa: E402
keys = sorted(sp.roster["relay"])
P = sp.rel[len(keys)]
for r, key in enumerate(keys):
    best = None
    for i in range(sp.grid.i(sp.t0), sp.grid.n, 4):
        x, y = P[i][r]
        dr = sp.line_dir(i)
        for lane, lx in sorted(sp.plan.lane_x.items()):
            if abs(x - lx) < sp.sc.lane_strip_m:
                ahead = (y - sp.ly[i]) * dr
                if 0 < ahead < clear and (best is None or ahead < best[0]):
                    best = (round(float(ahead), 1), lane, round(sp.grid.t(i), 1), round(float(abs(x - lx)), 1))
    print("relay place", key, "closest ahead in a strip (m, lane, t, dx):", best)
