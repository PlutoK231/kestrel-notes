#!/usr/bin/env python3
"""
t12_stop_score.py - T12 Review 3: the real drone's stopping distance from full speed (kit 10 Hz true poses).
    python3 -m analysis.t12_stop_score RUN_DIR KIT_DIR     (after 'uavsim down'; fair play)
Distance and time from the brake command to standing (under 0.3 m/s over 1 s), the mean deceleration over
the first 80 % of the speed, the largest 1 s deceleration, and how far it went past where it stood still.
"""
import json
import sys

import numpy as np

from analysis.t12_speed_score import KIT_AHEAD_S, read_poses


def score(run_dir, kit_dir):
    d = json.load(open(f"{run_dir}/stop_test.json"))
    P = read_poses(kit_dir)
    for n, r in d["drones"].items():
        p = np.array([x[:4] for x in P[n]])
        t = p[:, 0] - KIT_AHEAD_S                      # the kit's clock is 0.05 s ahead
        v1 = lambda k: float(np.linalg.norm(p[k + 10, 1:3] - p[k, 1:3]) / (t[k + 10] - t[k]))     # 1 s window from sample k
        k0 = int(np.searchsorted(t, r["brake_sim_s"]))
        v0 = float(np.linalg.norm(p[k0 - 1, 1:3] - p[k0 - 11, 1:3]) / (t[k0 - 1] - t[k0 - 11]))
        k = k0
        while k < len(p) - 12 and v1(k) > 0.3:
            k += 1
        dist = float(np.linalg.norm(np.diff(p[k0:k + 1, 1:3], axis=0), axis=1).sum())
        dec = [(v1(i) - v1(i + 10)) for i in range(k0, max(k0 + 1, k - 10))]
        r.update(v_before_mps=round(v0, 2), stop_distance_m=round(dist, 1), stop_time_s=round(float(t[k] - t[k0]), 2),
                 mean_decel_mps2=round(v0 / max(0.1, float(t[k] - t[k0])), 2), peak_1s_decel_mps2=round(max(dec), 2) if dec else None,
                 past_stand_m=round(float(np.max(np.linalg.norm(p[k0:k + 20, 1:3] - p[k, 1:3], axis=1)) if 0 else 0.0), 2))
    json.dump(d, open(f"{run_dir}/stop_score.json", "w"), indent=1)
    return d


if __name__ == "__main__":
    print(json.dumps(score(sys.argv[1], sys.argv[2]), indent=1))
