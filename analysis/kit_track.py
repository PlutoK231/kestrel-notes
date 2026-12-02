#!/usr/bin/env python3
"""
kit_track.py - export the organisers' 10 Hz pose log for a time window to CSV (task T6e).

Analysis only: run AFTER 'uavsim down' (it reads the organisers' run log, which mission
code must never read during a run - CLAUDE.md rule 3).

    python3 -m analysis.kit_track uavsim/uavsim_runs/<team>_<time> T_FROM T_TO OUT.csv

T_FROM / T_TO are in the kit's sim time (our common time + about 0.05 s, see t6b_score).
Each row: t, drone, x, y, z, and the horizontal speed from the previous sample (m/s).
Used for the step 1 timelines of T6e (landing phase of the T6d night runs).
"""

import csv
import math
import sys

from analysis.speed_check import read_kit_bag


def main(kit_dir, t_from, t_to, out):
    tracks = read_kit_bag(kit_dir)
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "drone", "x", "y", "z", "speed_h_mps"])
        for name, tr in sorted(tracks.items()):
            prev = None
            for t, x, y, z in tr:
                if t_from <= t <= t_to:
                    v = ""
                    if prev is not None and t > prev[0]:
                        v = round(math.hypot(x - prev[1], y - prev[2]) / (t - prev[0]), 3)
                    w.writerow([round(t, 3), name, round(x, 3), round(y, 3), round(z, 3), v])
                prev = (t, x, y, z)
    print(f"wrote {out}")


if __name__ == "__main__":
    main(sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4])
