#!/usr/bin/env python3
"""
t3_check.py - work out the T3 acceptance numbers from a finished demo run.
Reads only OUR files in the run folder (telemetry.csv, events.csv,
manifest.json, demo_result.json); never the simulator's own run log.

    python3 -m mission.tools.t3_check runs/T3_<UTC time>

Prints the results and saves them as check.json in the same folder:
  * landing: each drone's final distance from its spawn x, y, and armed state
  * minimum 3D distance between two AIRBORNE drones (both above 2 m), and when
  * geofence: number of telemetry rows outside the box (should be 0)
  * altitude during the laps (should be about 20 m)
  * clock: (a) GPS-time rate / boot-time rate per drone, (b) how far apart the
    drones' clocks are at the same moment, (c) real-time factor
"""

import csv
import itertools
import json
import math
import os
import statistics
import sys
from collections import defaultdict

from mission.fleet import parse_manifest
from mission.safety import Geofence, fence_from_config
from mission.settings import load_config


def main(run_dir):
    cfg = load_config()
    fence = fence_from_config(cfg)
    airborne_z = cfg["fleet"]["airborne_above_m"]
    vehicles = {v.name: v for v in parse_manifest(json.load(open(os.path.join(run_dir, "manifest.json"))))}

    rows = list(csv.DictReader(open(os.path.join(run_dir, "telemetry.csv"))))
    for r in rows:
        for k in ("sim_time_s", "wall_time_s", "x", "y", "z", "boot_time_s"):
            r[k] = float(r[k])
        r["gps_time_s"] = float(r["gps_time_s"]) if r["gps_time_s"] else None
        r["armed"] = r["armed"] == "1"
    # Rows written at the same moment share the same wall_time_s.
    moments = defaultdict(list)
    for r in rows:
        moments[r["wall_time_s"]].append(r)
    per_drone = defaultdict(list)
    for r in rows:
        per_drone[r["drone"]].append(r)
    events = list(csv.DictReader(open(os.path.join(run_dir, "events.csv"))))
    out = {}

    # ---- landing ----
    out["landing"] = {}
    for name, rs in per_drone.items():
        last = rs[-1]
        sx, sy, _ = vehicles[name].spawn_enu
        out["landing"][name] = {"distance_m": round(math.dist((last["x"], last["y"]), (sx, sy)), 3),
                                "armed": last["armed"], "z": last["z"]}

    # ---- separation between airborne drones ----
    best = (math.inf, None, None)
    for wall, rs in moments.items():
        up = [r for r in rs if r["z"] > airborne_z]
        for a, b in itertools.combinations(up, 2):
            d = math.dist((a["x"], a["y"], a["z"]), (b["x"], b["y"], b["z"]))
            if d < best[0]:
                best = (d, a["sim_time_s"], (a["drone"], b["drone"]))
    out["min_airborne_separation"] = {"distance_m": round(best[0], 2), "sim_time_s": best[1],
                                      "pair": best[2]}

    # ---- geofence ----
    exits = [(r["drone"], r["sim_time_s"], fence.violation(r["x"], r["y"], r["z"]))
             for r in rows if not fence.contains(r["x"], r["y"], r["z"])]
    out["geofence_exits"] = {"rows": len(exits), "first": exits[:5]}

    # ---- altitude during the laps ----
    t_start = next(float(e["sim_time_s"]) for e in events if e["event"] == "laps start")
    t_end = next(float(e["sim_time_s"]) for e in events if e["event"] == "laps end")
    lap_z = [r["z"] for r in rows if t_start <= r["sim_time_s"] <= t_end]
    out["laps"] = {"sim_s": round(t_end - t_start, 1), "z_min": round(min(lap_z), 2),
                   "z_max": round(max(lap_z), 2)}

    # ---- clock checks ----
    clock = {"gps_rate_vs_boot": {}, "gps_minus_boot_s": {}}
    for name, rs in per_drone.items():
        g = [r for r in rs if r["gps_time_s"] is not None]
        first, last = g[0], g[-1]
        clock["gps_rate_vs_boot"][name] = round((last["gps_time_s"] - first["gps_time_s"])
                                                / (last["boot_time_s"] - first["boot_time_s"]), 5)
        offsets = [r["gps_time_s"] - r["boot_time_s"] for r in g]
        clock["gps_minus_boot_s"][name] = {"first": round(offsets[0], 3), "last": round(offsets[-1], 3)}

    def spread(key):
        values = []
        for rs in moments.values():
            v = [r[key] for r in rs if r[key] is not None]
            if len(v) == len(vehicles):
                values.append(max(v) - min(v))
        return {"max_s": round(max(values), 3), "median_s": round(statistics.median(values), 3),
                "moments": len(values)}
    clock["gps_spread_between_drones"] = spread("gps_time_s")
    clock["boot_spread_between_drones"] = spread("boot_time_s")
    sims = sorted(moments)
    first_rows, last_rows = moments[sims[0]], moments[sims[-1]]
    d_sim = last_rows[0]["sim_time_s"] - first_rows[0]["sim_time_s"]
    d_wall = last_rows[0]["wall_time_s"] - first_rows[0]["wall_time_s"]
    clock["rtf"] = round(d_sim / d_wall, 3)
    clock["logged_sim_s"] = round(d_sim, 1)
    clock["logged_wall_s"] = round(d_wall, 1)
    out["clock"] = clock

    result_file = os.path.join(run_dir, "demo_result.json")
    if os.path.exists(result_file):
        out["demo"] = json.load(open(result_file))

    with open(os.path.join(run_dir, "check.json"), "w") as f:
        json.dump(out, f, indent=1)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main(sys.argv[1])
