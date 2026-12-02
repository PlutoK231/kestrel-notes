#!/usr/bin/env python3
"""
t6g_dry_table.py - one row per run for the T6g report (analysis only, after the runs).

For each run folder: runs analysis/t6a_check.py, then prints
  end reason, closest airborne pair (our telemetry: in dry runs the fake drones' positions
  are exact), the peak horizontal speed of any drone overall and after the GCS phase
  `land`, safety holds (all / after `land`), queue waits (T6g), landing duration after
  RECALL, the longest sortie, connectivity and whether every drone is on its own pad.

    python3 -m analysis.t6g_dry_table runs/<run1> runs/<run2> ...
"""

import csv
import json
import math
import os
import subprocess
import sys

from mission.logs import open_table


def peaks(run_dir, t_land):
    """(peak horizontal speed, drone, peak after t_land, drone) from telemetry.csv."""
    best, best_land = (0.0, ""), (0.0, "")
    with open_table(run_dir, "telemetry") as f:
        for r in csv.DictReader(f):
            if r["vx"] in ("", "nan"):
                continue
            sp = math.hypot(float(r["vx"]), float(r["vy"]))
            if sp > best[0]:
                best = (sp, r["drone"])
            if t_land is not None and float(r["t_common_s"]) >= t_land and sp > best_land[0]:
                best_land = (sp, r["drone"])
    return best, best_land


def holds_after(run_dir, t_land):
    n = 0
    with open(os.path.join(run_dir, "events.jsonl")) as f:
        for line in f:
            e = json.loads(line)
            if e.get("kind") == "safety_hold" and t_land is not None and e["t_common_s"] >= t_land:
                n += 1
    return n


def row(run_dir):
    subprocess.run([sys.executable, "-m", "analysis.t6a_check", run_dir], capture_output=True, check=True)
    c = json.load(open(os.path.join(run_dir, "t6a_check.json")))
    s = json.load(open(os.path.join(run_dir, "summary.json")))
    t_land = c["gcs_times"].get("land")
    (pk, pd), (pkl, pdl) = peaks(run_dir, t_land)
    air = [v for k, v in c["closest_m"].items() if k.startswith("airborne_pair")]
    close = min(air, key=lambda v: v["metres"]) if air else None
    return {
        "run": os.path.basename(run_dir.rstrip("/")),
        "end": s.get("end"),
        "pairs_below_R_SAFE": c["airborne_pairs_below_R_SAFE"],
        "closest_airborne_m": close and close["metres"], "closest_pair": close and close["pair"],
        "closest_t": close and close["t"],
        "landing_to_parked_m": c["closest_m"].get("airborne_to_parked", {}).get("metres"),
        "peak_mps": round(pk, 2), "peak_drone": pd, "peak_after_land_mps": round(pkl, 2),
        "holds": c["safety_holds"], "holds_after_land": holds_after(run_dir, t_land),
        "queue_waits": sum((s.get("queue_waits") or {}).values()),
        "landing_s_after_recall": c["landing_duration_s_after_recall"],
        "max_sortie_s": c["max_sortie_s"], "cap_s": c["sortie_cap_s"],
        "connectivity_100": c["connectivity_all_100pct"], "on_own_pads": c["all_landed_on_own_pad"],
    }


if __name__ == "__main__":
    for d in sys.argv[1:]:
        try:
            print(json.dumps(row(d)))
        except Exception as exc:          # a run that did not finish has no summary.json
            print(json.dumps({"run": os.path.basename(d.rstrip("/")), "error": repr(exc)}))
