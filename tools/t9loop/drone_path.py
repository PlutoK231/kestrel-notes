"""Print one drone's flown path (and our commanded point) from a run's telemetry, for a time window
(T9 loop diagnostics, after a run only).

Usage: python3 tools/t9loop/drone_path.py <run folder> <drone suffix, e.g. 23> <t_from> <t_to> [step s]
"""
import csv
import sys


def main(run, who, t_a, t_b, step=1.0):
    name = "ardupilot_iris_gimbal_" + who.lstrip("_")
    nxt = t_a
    for r in csv.DictReader(open(f"{run}/telemetry.csv")):
        t = float(r["t_common_s"])
        if r["drone"] != name or t < nxt or t > t_b:
            continue
        nxt = t + step
        print(f"{t:7.1f} {r['state']:14} x {float(r['x']):7.1f} y {float(r['y']):6.1f} z {float(r['z']):5.1f}"
              f"  cmd ({r['cmd_x']}, {r['cmd_y']})")


if __name__ == "__main__":
    a = sys.argv
    main(a[1], a[2], float(a[3]), float(a[4]), float(a[5]) if len(a) > 5 else 1.0)
