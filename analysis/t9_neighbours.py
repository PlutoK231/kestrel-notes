"""T9 diagnosis (after a run only): which drones were within 40 m of one drone at given times.

Usage: python analysis/t9_neighbours.py <run folder> <drone number> <time s> [<time s> ...]
Reads the run's telemetry.csv (our own log, written after the fact - fair play: post-run only).
Prints, for each time, the drone's state and position and every other drone within 40 m.
"""
import csv
import math
import sys


def main():
    run, name, times = sys.argv[1], sys.argv[2], [float(t) for t in sys.argv[3:]]
    last, done = {}, set()
    with open(run + "/telemetry.csv") as f:
        for r in csv.DictReader(f):
            t = float(r["t_common_s"])
            last[r["drone"]] = r
            for T in times:
                if T in done or t < T + 1.0:
                    continue
                done.add(T)
                me = last["ardupilot_iris_gimbal_" + name]
                p = [float(me[k]) for k in "xyz"]
                print("==", T, "me", me["state"], [round(v, 1) for v in p])
                for n, o in sorted(last.items()):
                    q = [float(o[k]) for k in "xyz"]
                    d = math.dist(p, q)
                    if n != me["drone"] and d < 40:
                        print("  ", n[-12:], o["state"], [round(v, 1) for v in q], round(d, 1))


if __name__ == "__main__":
    main()
