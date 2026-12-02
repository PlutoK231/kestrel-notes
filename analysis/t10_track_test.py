#!/usr/bin/env python3
"""
t10_track_test.py - T10 Review 2 item 3c: read a simulator track test's telemetry.csv (written by
mission/tools/t10_track_test.py) AFTER the run and split the tracking error per phase into

    total      distance to where the track says the drone should be at that moment
    off-path   distance to the nearest point of its own track within +-lag_s of that moment
               (how far it is from the PATH; what the separation margin has to cover sideways)
    lag        how far behind in time it is on that path (s; + = late)

    python -m analysis.t10_track_test runs/T10_track_<UTC> [--lag-s 4]
Prints a table and writes phases.json into the run folder.
"""
import argparse
import csv
import json
import os
from collections import defaultdict

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--lag-s", type=float, default=4.0)
    a = ap.parse_args()
    rows = defaultdict(list)
    for r in csv.DictReader(open(os.path.join(a.run_dir, "telemetry.csv"))):
        rows[r["drone"]].append(r)
    per = defaultdict(lambda: defaultdict(list))            # phase -> measure -> values
    per_drone = {}
    for name, rs in rows.items():
        t = np.array([float(r["sim_s"]) for r in rs])
        P = np.array([[float(r[k]) for k in ("x", "y", "z")] for r in rs])
        T = np.array([[float(r[k]) for k in ("tx", "ty", "tz")] for r in rs])
        worst = 0.0
        for i, r in enumerate(rs):
            ph = r["phase"]
            if ph == "pad":
                continue
            lo, hi = np.searchsorted(t, t[i] - a.lag_s), np.searchsorted(t, t[i] + a.lag_s)
            d = np.linalg.norm(T[lo:hi] - P[i], axis=1)
            k = int(d.argmin())
            per[ph]["total"].append(float(np.linalg.norm(T[i] - P[i])))
            per[ph]["off_path"].append(float(d[k]))
            per[ph]["lag"].append(float(t[i] - t[lo + k]))
            if ph not in ("LAND", "lift-off"):
                worst = max(worst, float(d[k]))
        per_drone[name] = round(worst, 2)
    out = {}
    print(f"{'phase':10s} {'total p50/p99/max (m)':>24s} {'off-path p50/p99/max (m)':>26s} {'lag p50/max (s)':>16s}")
    for ph in ("lift-off", "climb", "corridor", "ride", "down", "beside", "slide", "climb-out", "home", "hold", "descent", "LAND"):
        v = per.get(ph)
        if not v:
            continue
        q = lambda x, p: round(float(np.percentile(x, p)), 2)
        out[ph] = {"total_m": [q(v["total"], 50), q(v["total"], 99), round(max(v["total"]), 2)],
                   "off_path_m": [q(v["off_path"], 50), q(v["off_path"], 99), round(max(v["off_path"]), 2)],
                   "lag_s": [q(v["lag"], 50), round(max(v["lag"]), 2)]}
        o = out[ph]
        print(f"{ph:10s} {o['total_m'][0]:7.2f} {o['total_m'][1]:7.2f} {o['total_m'][2]:7.2f}   "
              f"{o['off_path_m'][0]:7.2f} {o['off_path_m'][1]:7.2f} {o['off_path_m'][2]:7.2f}   {o['lag_s'][0]:6.2f} {o['lag_s'][1]:6.2f}")
    fl = [x for ph, v in per.items() if ph not in ("LAND", "lift-off") for x in v["off_path"]]
    out["all_but_liftoff_and_land"] = {"off_path_p99_m": round(float(np.percentile(fl, 99)), 2),
                                       "off_path_p99_9_m": round(float(np.percentile(fl, 99.9)), 2), "off_path_max_m": round(max(fl), 2)}
    out["worst_off_path_per_drone_m"] = per_drone
    print(out["all_but_liftoff_and_land"], per_drone)
    json.dump(out, open(os.path.join(a.run_dir, "phases.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
