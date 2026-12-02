"""Snapshot of the airborne drones of a finished run at given sim times (T9 loop helper).

Usage: python3 tools/t9loop/snap.py <run_dir> t1 [t2 ...]

Reads the run's own telemetry.csv after the run (never during a run). Prints per drone:
name, role, slot, state, x, y, z, and the nearest airborne neighbour within the radio range,
sorted west to east, so a radio gap or a crowding can be seen at a glance.
"""
import csv
import math
import sys

rd = sys.argv[1]
want = [float(a) for a in sys.argv[2:]]
snap = {round(t): {} for t in want}
for r in csv.DictReader(open(rd + "/telemetry.csv")):
    k = round(float(r["t_common_s"]))
    if k in snap and r["x"]:
        snap[k][r["drone"].rsplit("_", 1)[-1]] = (float(r["x"]), float(r["y"]), float(r["z"]),
                                                   r["role"], r["slot"], r["state"])
for k, d in snap.items():
    print("t %d" % k)
    air = {n: v for n, v in d.items() if v[2] > 3}
    for n, v in sorted(air.items(), key=lambda x: x[1][0]):
        nb = sorted((math.dist(v[:3], w[:3]), m) for m, w in air.items() if m != n)
        near = " ".join("%s:%.0f" % (m, dd) for dd, m in nb[:3])
        print("  %3s %-9s %-3s %-14s %7.1f %7.1f %5.1f   %s" % (n, v[3], v[4], v[5], v[0], v[1], v[2], near))
