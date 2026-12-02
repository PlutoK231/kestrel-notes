#!/usr/bin/env python3
"""
t4_clock_replay.py - check the camera-clock correction on a finished T4 run.

Analysis only (reads ground truth): run AFTER 'uavsim down'.

    python3 -m analysis.t4_clock_replay runs/T4_20m_<time> uavsim/uavsim_runs/<team>_<time> OFFSET_S

For every confirmed sighting in the run, it re-detects the marker in the saved
frames (frames/), works out each frame's ground position with the drone's
position looked up at (image time - offset), averages per sighting, and compares
with the truth. It does this for offset 0 (what the run used) and for OFFSET_S
(the camera-vs-autopilot offset measured live by the fixed detector), and
prints the error and the along-track error split by direction of flight.
Positions come from the run's telemetry.csv (5 Hz), interpolated.
"""

import bisect
import csv
import json
import math
import os
import statistics
import sys

import cv2

from mission.detect import find_markers, make_aruco_detector, pixel_to_ground
from mission.settings import load_config


def main(run_dir, kit_dir, offset):
    cfg = load_config()
    det = make_aruco_detector(cfg["detect"])
    hfov = cfg["camera_hfov_rad"]
    gt = json.load(open(os.path.join(kit_dir, "ground_truth.json")))
    truth = {r["marker"]["aruco_id"]: r["marker"]["enu"][:2] for r in gt["rois"]}
    tele = list(csv.DictReader(open(os.path.join(run_dir, "telemetry.csv"))))
    ts = [float(r["sim_time_s"]) for r in tele]

    def pose(t):
        i = bisect.bisect_left(ts, t)
        a, b = tele[max(i - 1, 0)], tele[min(i, len(tele) - 1)]
        ta, tb = float(a["sim_time_s"]), float(b["sim_time_s"])
        f = (t - ta) / (tb - ta) if tb > ta else 0.0
        return [float(a[k]) + f * (float(b[k]) - float(a[k])) for k in ("x", "y", "z", "vy")] + [float(b["heading_deg"])]

    frames_dir = os.path.join(run_dir, "frames")
    frame_times = sorted(float(f[:-4]) for f in os.listdir(frames_dir))
    sightings = [s for s in csv.DictReader(open(os.path.join(run_dir, "sightings.csv"))) if s["confirmed"] == "1"]
    results = {0.0: [], offset: []}
    for s in sightings:
        mid = int(s["marker_id"])
        t0, t1 = float(s["start_t"]), float(s["end_t"])
        per = {0.0: [], offset: []}
        vy = None
        for t in frame_times[bisect.bisect_left(frame_times, t0):bisect.bisect_right(frame_times, t1)]:
            img = cv2.imread(os.path.join(frames_dir, f"{t:010.3f}.jpg"))
            fx = (img.shape[1] / 2) / math.tan(hfov / 2)
            for i, u, v in find_markers(det, img):
                if i != mid:
                    continue
                for off in per:
                    x, y, z, vy_, hd = pose(t - off)
                    vy = vy_
                    per[off].append(pixel_to_ground(u, v, img.shape[1], img.shape[0], fx, x, y, z, hd))
        for off, pts in per.items():
            if pts:
                ex = statistics.mean(p[0] for p in pts)
                ey = statistics.mean(p[1] for p in pts)
                results[off].append((math.dist((ex, ey), truth[mid]), ey - truth[mid][1], vy))
    for off, rs in results.items():
        north = [r[1] for r in rs if r[2] is not None and r[2] > 5]
        south = [r[1] for r in rs if r[2] is not None and r[2] < -5]
        print(json.dumps({"offset_s": off, "sightings": len(rs),
                          "error_mean_m": round(statistics.mean(r[0] for r in rs), 3),
                          "error_max_m": round(max(r[0] for r in rs), 3),
                          "along_track_northbound_mean_m": round(statistics.mean(north), 3) if north else None,
                          "along_track_southbound_mean_m": round(statistics.mean(south), 3) if south else None}))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], float(sys.argv[3]))
