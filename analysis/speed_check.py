#!/usr/bin/env python3
"""
speed_check.py - how fast did each drone really fly? (task T4b, decision D18)

Analysis only: run AFTER 'uavsim down' (it reads the organisers' run log).

    python3 -m analysis.speed_check uavsim/uavsim_runs/<team>_<time> [runs/<our run>]
    python3 -m analysis.speed_check - runs/<our run>      (dry run: our telemetry only)

1. The kit's own pose log (ROS 2 bag, topic /uavsim/poses, true positions at
   10 Hz of sim time): this is what the organisers will measure.
2. Our telemetry.csv (5 Hz, positions from the drone's own autopilot), if given.

For each drone: the maximum horizontal and 3D speed, from position differences
over about 0.1 s (consecutive samples) and over 1.0 s, and when each happened
(sim time). D18: the organisers' log must never show more than speed_limit_mps
(mission.yaml, 9.9 m/s).
Writes speed_check.json into our run folder if one is given.
"""

import bisect
import csv
import json
import math
import os
import sys
from collections import defaultdict

from mission.settings import load_config

LIMIT_MPS = load_config()["speed_limit_mps"]      # D18, from mission.yaml (9.9 m/s)


def read_kit_bag(kit_dir):
    """{drone name: [(t, x, y, z)]} from the kit's pose bag (true positions)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=os.path.join(kit_dir, "bag"), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    tracks = defaultdict(list)
    while reader.has_next():
        _topic, data, _t = reader.read_next()
        for tr in deserialize_message(data, TFMessage).transforms:
            p = tr.transform.translation
            t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            tracks[tr.child_frame_id].append((t, p.x, p.y, p.z))
    return {k: sorted(v) for k, v in tracks.items()}


def read_telemetry(run_dir):
    """{drone name: [(t, x, y, z)]} from our telemetry.csv. T4 runs have one drone and a
    sim_time_s column; mission runs (T6 on) have every drone and t_common_s (T6c fix)."""
    from mission.logs import open_table
    name = json.load(open(os.path.join(run_dir, "manifest.json")))["vehicles"][0]["name"]
    with open_table(run_dir, "telemetry") as f:
        rows = list(csv.DictReader(f))
    tracks = defaultdict(list)
    for r in rows:
        t = r.get("t_common_s") or r.get("sim_time_s")
        if t in (None, "") or r.get("x") in (None, ""):
            continue
        tracks[r.get("drone") or name].append((float(t), float(r["x"]), float(r["y"]), float(r["z"])))
    return {n: sorted(tr) for n, tr in tracks.items()}


def max_speeds(track, window_s):
    """Max horizontal and 3D speed over position differences ~window_s apart.
    For each sample, the partner is the sample closest to window_s earlier
    (accepted if its gap is within 50% of window_s)."""
    ts = [p[0] for p in track]
    best = {"horizontal": (0.0, None), "3d": (0.0, None)}
    for i, (t, x, y, z) in enumerate(track):
        j = bisect.bisect_left(ts, t - window_s)
        cands = [k for k in (j - 1, j) if 0 <= k < i]
        if not cands:
            continue
        k = min(cands, key=lambda k: abs((t - ts[k]) - window_s))
        dt = t - ts[k]
        if abs(dt - window_s) > 0.5 * window_s:
            continue                      # a gap in the log: no fair partner
        _, x0, y0, z0 = track[k]
        h = math.hypot(x - x0, y - y0) / dt
        d3 = math.sqrt((x - x0) ** 2 + (y - y0) ** 2 + (z - z0) ** 2) / dt
        if h > best["horizontal"][0]:
            best["horizontal"] = (h, t)
        if d3 > best["3d"][0]:
            best["3d"] = (d3, t)
    return {k: {"max_mps": round(v, 3), "at_sim_s": round(t, 2) if t is not None else None}
            for k, (v, t) in best.items()}


def summarise(tracks, short_s):
    out = {}
    for name, track in tracks.items():
        out[name] = {"samples": len(track),
                     f"over_{short_s:g}s": max_speeds(track, short_s),
                     "over_1s": max_speeds(track, 1.0)}
    return out


def main(kit_dir, run_dir=None):
    result = {"limit_mps": LIMIT_MPS}
    if kit_dir and kit_dir != "-":
        result["kit_pose_log"] = summarise(read_kit_bag(kit_dir), 0.1)
    if run_dir:
        # Our telemetry is 5 Hz at best, so its shortest difference is 0.2 s.
        result["our_telemetry"] = summarise(read_telemetry(run_dir), 0.2)
    if "kit_pose_log" in result:
        worst = max(v["over_0.1s"][k]["max_mps"] for v in result["kit_pose_log"].values()
                    for k in ("horizontal", "3d"))
        result["kit_max_0.1s_mps"] = worst
        result["within_limit"] = worst <= LIMIT_MPS
    else:
        worst = max(v["over_0.2s"][k]["max_mps"] for v in result["our_telemetry"].values()
                    for k in ("horizontal", "3d"))
        result["telemetry_max_0.2s_mps"] = worst
    if run_dir:
        with open(os.path.join(run_dir, "speed_check.json"), "w") as f:
            json.dump(result, f, indent=1)
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
