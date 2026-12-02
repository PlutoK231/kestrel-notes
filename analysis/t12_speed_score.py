#!/usr/bin/env python3
"""
t12_speed_score.py - T12 Rev 2 item 3: what the real autopilot did in the speed test, from the kit's own
10 Hz pose log (true positions and attitude). Run AFTER 'uavsim down' (analysis only, fair play).

    python3 -m analysis.t12_speed_score RUN_DIR KIT_DIR   (inside a container that has ROS)

RUN_DIR = runs/T12_speed_<UTC> (speed_test.json), KIT_DIR = the kit's run folder. Per phase of the
flight, from the true positions: the steady and the peak horizontal speed, the tracking error (distance
to where the track says the drone should be at that moment), how far behind in time along the path
(not measured), the tilt, and for the stop at the end of the outward leg: the distance and the time from
the moment the commanded track starts to slow down until the drone's speed is under 0.3 m/s.
The kit's clock is 0.05 s ahead of the fleet's common time (speed_check / t6b_score).
"""
import bisect
import json
import math
import os
import sys

import numpy as np

KIT_AHEAD_S = 0.05


def read_poses(kit_dir):
    """{drone: [(t, x, y, z, tilt_deg)]} from the kit's pose bag."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(kit_dir, "bag"), storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    tr = {}
    while r.has_next():
        _t, data, _s = r.read_next()
        for x in deserialize_message(data, TFMessage).transforms:
            t = x.header.stamp.sec + x.header.stamp.nanosec * 1e-9
            q = x.transform.rotation
            p = x.transform.translation
            # the angle between the body's up axis and the world's: 2 acos(|w of the yaw-free part|)
            up = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
            tr.setdefault(x.child_frame_id, []).append((t, p.x, p.y, p.z, math.degrees(math.acos(max(-1.0, min(1.0, up))))))
    return {k: sorted(v) for k, v in tr.items()}


def score(run_dir, kit_dir):
    doc = json.load(open(os.path.join(run_dir, "speed_test.json")))
    poses = read_poses(kit_dir)
    t0 = doc["t0_sim"] + KIT_AHEAD_S
    out = {"speed_mps": doc["speed_mps"], "accel_mps2": doc["accel_mps2"], "drones": {}}
    for name, track in doc["drones"].items():
        p = np.array([r[:5] for r in poses.get(name, [])])
        if len(p) < 20:
            continue
        ts = np.array([r[0] for r in track])
        xyz = np.array([[r[2], r[3], r[4]] for r in track])
        ph = [r[1] for r in track]
        rel = p[:, 0] - t0
        dt = np.gradient(rel)
        v = np.hypot(np.gradient(p[:, 1]), np.gradient(p[:, 2])) / np.maximum(dt, 1e-6)
        d = {}
        for phase in ("out", "back", "climb", "sink", "end-hold"):
            idx = [i for i, x in enumerate(ph) if x == phase]
            if not idx:
                continue
            a, b = ts[idx[0]], ts[idx[-1]]
            m = (rel >= a) & (rel <= b + 0.5)
            if not m.any():
                continue
            want = np.array([np.interp(rel[m], ts, xyz[:, c]) for c in range(3)]).T
            err = np.linalg.norm(p[m, 1:4] - want, axis=1)
            sp = v[m]
            # speed over a 1 s window too (positions 1 s apart): the 10 Hz log's jitter does not reach it
            q = p[m]
            j = np.minimum(np.arange(len(q)) + 10, len(q) - 1)
            p1 = np.linalg.norm(q[j, 1:3] - q[:, 1:3], axis=1) / np.maximum(q[j, 0] - q[:, 0], 1e-6)
            p1 = p1[(q[j, 0] - q[:, 0]) > 0.9]
            vert = np.abs(q[j, 3] - q[:, 3]) / np.maximum(q[j, 0] - q[:, 0], 1e-6)
            moving = sp > 0.9 * doc["speed_mps"]
            d[phase] = {"peak_h_1s_mps": round(float(p1.max()), 2) if len(p1) else None, "peak_vertical_1s_mps": round(float(vert.max()), 2),
                        "vertical_overshoot_m": round(float(max(q[:, 3].max() - xyz[idx[0]:idx[-1] + 1, 2].max(), 0.0)), 2),
                        "peak_h_mps": round(float(sp.max()), 2),
                        "steady_h_mps": round(float(np.median(sp[moving])), 2) if moving.sum() > 5 else None,
                        "tilt_max_deg": round(float(p[m, 4].max()), 1),
                        "err_p50_m": round(float(np.percentile(err, 50)), 2), "err_p99_m": round(float(np.percentile(err, 99)), 2),
                        "err_max_m": round(float(err.max()), 2)}
            if phase == "out":
                i_end = idx[-1]
                # the planned slow-down starts v^2 / 2a before the path's end, i.e. v / a seconds before it
                t_stop0 = b - doc["speed_mps"] / doc["accel_mps2"]
                k0 = int(np.searchsorted(rel, t_stop0))
                k1 = next((k for k in range(k0, len(rel)) if rel[k] > b and v[k] < 0.3), None)
                if k1:
                    path = float(np.linalg.norm(np.diff(p[k0:k1 + 1, 1:3], axis=0), axis=1).sum())
                    d["stop"] = {"v_at_start_mps": round(float(v[k0]), 2), "distance_m": round(path, 1),
                                 "time_s": round(float(rel[k1] - rel[k0]), 2),
                                 # furthest past the path's end, along the direction of travel there
                                 "past_end_m": round(float(max(0.0, np.max((p[k0:k1 + 1, 1:3] - xyz[i_end, :2]) @ (
                                     (xyz[i_end, :2] - xyz[i_end - 6, :2]) / max(1e-9, float(np.linalg.norm(xyz[i_end, :2] - xyz[i_end - 6, :2]))))))), 2)}
        out["drones"][name] = d
    json.dump(out, open(os.path.join(run_dir, "speed_score.json"), "w"), indent=1)
    return out


if __name__ == "__main__":
    res = score(sys.argv[1], sys.argv[2])
    print(json.dumps(res, indent=1))
