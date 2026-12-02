#!/usr/bin/env python3
"""
accel_measure.py - how hard does the real autopilot speed up and brake? (task T6c, D28 d)

Analysis only, after a run: reads the kit's 10 Hz pose log and, for every drone, works out
the horizontal speed (position differences over 0.2 s) and the rate of change of that speed
over 1.0 s. The fake drones of the dry run (mission/tools/t5_dry_run.py) take their limits
from these numbers (mission.yaml fake_drone block).

    python3 -m analysis.accel_measure uavsim/uavsim_runs/<kit run> [out.json]
"""

import json
import math
import sys

from analysis.speed_check import read_kit_bag


def speeds(track, dt=0.2):
    """[(t, horizontal speed)] from position differences ~dt apart (10 Hz log)."""
    out = []
    step = max(1, round(dt / 0.1))
    for i in range(step, len(track)):
        t0, x0, y0, _ = track[i - step]
        t1, x1, y1, _ = track[i]
        if 0.5 * dt < t1 - t0 < 1.5 * dt:
            out.append(((t0 + t1) / 2, math.hypot(x1 - x0, y1 - y0) / (t1 - t0)))
    return out


def accels(sp, window=1.0):
    """[(t, d speed / dt)] over ~window seconds."""
    out, j = [], 0
    for i, (t, v) in enumerate(sp):
        while j < i and sp[j][0] < t - window:
            j += 1
        if j < i and 0.7 * window < t - sp[j][0] < 1.3 * window:
            out.append((t, (v - sp[j][1]) / (t - sp[j][0])))
    return out


def main(kit_dir, out=None):
    tracks = read_kit_bag(kit_dir)
    res = {}
    for n, tr in sorted(tracks.items()):
        a = accels(speeds(tr))
        if not a:
            continue
        acc = sorted(v for _, v in a)
        k = len(acc)
        res[n] = {"max_speed_up_mps2": round(acc[-1], 2), "p99_speed_up_mps2": round(acc[int(0.99 * (k - 1))], 2),
                  "max_braking_mps2": round(-acc[0], 2), "p01_braking_mps2": round(-acc[int(0.01 * (k - 1))], 2),
                  "max_braking_at_s": round(min(a, key=lambda p: p[1])[0], 1)}
    allv = list(res.values())
    res["_fleet"] = {"max_speed_up_mps2": max(r["max_speed_up_mps2"] for r in allv),
                     "max_braking_mps2": max(r["max_braking_mps2"] for r in allv)}
    print(json.dumps(res, indent=1))
    if out:
        json.dump(res, open(out, "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
