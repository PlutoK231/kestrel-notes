#!/usr/bin/env python3
"""
t3_square.py - the T3 demo. Runs INSIDE the simulator container, after
'uavsim up mission/scenarios/t3_square.yaml'.

    cd /workspace && source /opt/ros/humble/setup.bash
    python3 -m mission.tools.t3_square

What it does (task T3, item 4):
  1. Launch the drones ONE AT A TIME: the next one starts only when the
     previous one is at least 25 m above its pad. Each climbs to 45 m, points
     its camera down, flies at 45 m to its own corner of a 100 m square
     centred on (-300, 0), then descends to 20 m.
  2. Save one camera image per drone at 20 m (its own ROS 2 camera topic).
  3. All drones move to the next corner together, for 2 laps.
  4. Come home ONE AT A TIME at 70 m and land on their own pads.
  5. Throughout, write runs/T3_<UTC time>/telemetry.csv: one row per drone per
     simulated second. Phase changes go to events.csv. A summary at the end.

Which drone gets which corner: the first drone launched goes to the farthest
corner, so later drones never fly over a corner that is already occupied.
All settings are in mission/config/mission.yaml (block 't3_demo').
"""

import csv
import json
import math
import os
import shutil
import sys
import threading
import time
from datetime import datetime, timezone

import cv2
import numpy as np

from mission.fleet import Fleet, load_manifest
from mission.settings import load_config, load_params, repo_path

HEADING = 0.0   # every drone faces north (SPEC section 4.1)


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


# ---------------------------------------------------------------------------
# Telemetry log: one row per drone per simulated second.
# ---------------------------------------------------------------------------
class TelemetryLogger(threading.Thread):
    FIELDS = ["sim_time_s", "wall_time_s", "drone", "x", "y", "z", "vx", "vy", "vz",
              "heading_deg", "armed", "mode", "gps_time_s", "boot_time_s", "heartbeat_age_s"]

    def __init__(self, fleet, path, rate_hz):
        super().__init__(daemon=True)
        self.fleet, self.period = fleet, 1.0 / rate_hz
        self.file = open(path, "w", newline="")
        self.out = csv.DictWriter(self.file, fieldnames=self.FIELDS)
        self.out.writeheader()
        self.stop = threading.Event()

    def run(self):
        next_t = None
        while True:
            stopping = self.stop.is_set()
            now = self.fleet.sim_time()
            # Write a row every period, and always one last row when told to stop
            # (so the file ends with every drone's final state).
            if now is not None and (stopping or next_t is None or now >= next_t):
                wall = time.time()
                for name in self.fleet.names:
                    t = self.fleet.drone(name).telemetry()
                    self.out.writerow({
                        "sim_time_s": f"{now:.3f}", "wall_time_s": f"{wall:.3f}", "drone": name,
                        "x": f"{t.x:.3f}", "y": f"{t.y:.3f}", "z": f"{t.z:.3f}",
                        "vx": f"{t.vx:.3f}", "vy": f"{t.vy:.3f}", "vz": f"{t.vz:.3f}",
                        "heading_deg": f"{t.heading_deg:.1f}", "armed": int(t.armed), "mode": t.mode,
                        "gps_time_s": f"{t.gps_time_s:.6f}" if t.gps_time_s else "",
                        "boot_time_s": f"{t.boot_time_s:.3f}",
                        "heartbeat_age_s": f"{t.heartbeat_age_s:.2f}" if t.heartbeat_age_s is not None else ""})
                self.file.flush()
                # Next row at the next whole period (never drift, never double up).
                next_t = (math.floor(now / self.period) + 1) * self.period
            if stopping:
                break
            time.sleep(0.02)
        self.file.close()


# ---------------------------------------------------------------------------
# Camera: grab one frame from a drone's OWN ROS 2 image topic.
# ---------------------------------------------------------------------------
class Camera:
    def __init__(self, topics):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        rclpy.init()
        self.node = rclpy.create_node("t3_camera_grab")
        self.latest, self.count = {}, {}
        self.lock = threading.Lock()
        for topic in topics:
            self.count[topic] = 0
            self.node.create_subscription(Image, topic, self._callback(topic), qos_profile_sensor_data)
        self.rclpy = rclpy
        self.thread = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self.thread.start()

    def close(self):
        """Stop ROS 2 cleanly (otherwise Python's exit aborts the spinning thread)."""
        self.rclpy.shutdown()
        self.thread.join(timeout=5)
        self.node.destroy_node()

    def _callback(self, topic):
        def cb(msg):
            with self.lock:
                self.latest[topic] = msg
                self.count[topic] += 1
        return cb

    def grab(self, topic, timeout_wall_s=60):
        """Wait for a frame that arrives AFTER this call, then return it as an OpenCV image."""
        with self.lock:
            start = self.count[topic]
        deadline = time.time() + timeout_wall_s
        while time.time() < deadline:
            with self.lock:
                if self.count[topic] > start:
                    msg = self.latest[topic]
                    break
            time.sleep(0.05)
        else:
            return None
        img = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
        img = img[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        return img


# ---------------------------------------------------------------------------
# Helpers.
# ---------------------------------------------------------------------------
class Events:
    """events.csv: sim time, wall time, what happened."""

    def __init__(self, fleet, path):
        self.fleet = fleet
        self.file = open(path, "w", newline="")
        self.out = csv.writer(self.file)
        self.out.writerow(["sim_time_s", "wall_time_s", "event"])

    def __call__(self, text):
        now = self.fleet.sim_time()
        self.out.writerow([f"{now:.3f}" if now is not None else "", f"{time.time():.3f}", text])
        self.file.flush()
        log(text)


def in_parallel(jobs):
    """Run several functions at once (one thread each); return their results in order."""
    results = [None] * len(jobs)

    def run(i, job):
        results[i] = job()
    threads = [threading.Thread(target=run, args=(i, j)) for i, j in enumerate(jobs)]
    for th in threads:
        th.start()
    for th in threads:
        th.join()
    return results


def square_corners(centre, side):
    """The 4 corners, anticlockwise from south-west, in ENU (x, y)."""
    cx, cy, h = centre[0], centre[1], side / 2.0
    return [(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h)]


def assign_corners(fleet, corners):
    """Which corner (index into corners) each drone flies to.

    The first two drones launched take the two FAR corners and the last two the
    NEAR ones, so no drone flies over an occupied corner on its way out. Within
    each pair, the drone on the more southern pad takes the southern corner, so
    the two paths spread apart instead of crossing."""
    if len(fleet.names) != 4:
        raise SystemExit(f"the square demo needs exactly 4 drones, the manifest has {len(fleet.names)}")
    apron_x = sum(fleet.drone(n).info.spawn_enu[0] for n in fleet.names) / 4
    by_distance = sorted(range(4), key=lambda k: -abs(corners[k][0] - apron_x))
    assignment = {}
    for pair in (0, 1):
        names = fleet.names[2 * pair: 2 * pair + 2]
        names = sorted(names, key=lambda n: fleet.drone(n).info.spawn_enu[1])         # south pad first
        ks = sorted(by_distance[2 * pair: 2 * pair + 2], key=lambda k: corners[k][1])  # south corner first
        assignment.update(zip(names, ks))
    return assignment


class Failed(Exception):
    pass


def check(result, event):
    if not result:
        event(f"FAILED: {result.reason}")
        raise Failed(result.reason)
    return result


# ---------------------------------------------------------------------------
# The demo.
# ---------------------------------------------------------------------------
def main():
    cfg = load_config()
    demo = cfg["t3_demo"]
    params = load_params(cfg["params_file"])
    alt_work, alt_out, alt_back = cfg["survey_alt_m"], cfg["transit_out_alt_m"], cfg["transit_back_alt_m"]

    run_dir = os.path.join(repo_path(demo["runs_dir"]),
                           "T3_" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ"))
    os.makedirs(os.path.join(run_dir, "images"))
    shutil.copy(cfg["manifest"], os.path.join(run_dir, "manifest.json"))
    log(f"run folder {run_dir}; params {params}")

    fleet = Fleet(load_manifest(cfg["manifest"]), cfg)
    r = fleet.connect_all()
    log(r.reason)
    if not r:
        return 1
    event = Events(fleet, os.path.join(run_dir, "events.csv"))
    logger = TelemetryLogger(fleet, os.path.join(run_dir, "telemetry.csv"), demo["telemetry_log_hz"])
    logger.start()
    camera = Camera([fleet.drone(n).info.camera_topic for n in fleet.names])

    corners = square_corners(demo["square_centre"], demo["square_side_m"])
    corner_of = assign_corners(fleet, corners)
    drones = [fleet.drone(n) for n in fleet.names]
    wall0, sim0 = time.time(), fleet.sim_time()
    event(f"demo start; corners {corners}; assignment {corner_of}")
    ok = True
    outbound = []

    try:
        # ---- 1. launch one at a time -----------------------------------------
        def fly_out(d):
            cx, cy = corners[corner_of[d.name]]
            for step in (d.set_guided, d.arm, lambda: d.set_speed(cfg["speed_mps"]),
                         lambda: d.takeoff(alt_out), d.point_camera_down,
                         lambda: d.fly_to(cx, cy, alt_out, HEADING),        # our route (D19)
                         lambda: d.change_altitude(alt_work, HEADING)):
                r = step()
                if not r:
                    return r
            return r

        results = {}
        for d in drones:
            event(f"{d.name}: launch")
            th = threading.Thread(target=lambda d=d: results.__setitem__(d.name, fly_out(d)))
            th.start()
            outbound.append(th)
            pad_z = d.info.spawn_enu[2]
            # Wait (sim time) until it is high enough above its pad, or its job ended.
            while th.is_alive() and d.telemetry().z < pad_z + demo["launch_next_above_m"]:
                time.sleep(cfg["fleet"]["poll_wall_s"])
            if not th.is_alive():
                check(results[d.name], event)
            event(f"{d.name}: {d.telemetry().z - pad_z:.1f} m above its pad, next may launch")
        for th in outbound:
            th.join()
        for d in drones:
            check(results[d.name], event)
        event("all drones at their corners at 20 m")

        # ---- 2. one camera image per drone, at 20 m --------------------------
        for d in drones:
            img = camera.grab(d.info.camera_topic)
            t = d.telemetry()
            if img is None:
                event(f"{d.name}: no camera frame received")
                ok = False
                continue
            path = os.path.join(run_dir, "images", f"{d.name}_z{t.z:.0f}m.png")
            cv2.imwrite(path, img)
            event(f"{d.name}: image saved at z {t.z:.1f} m: {os.path.basename(path)}")

        # ---- 3. two laps, all moving to the next corner together ------------
        event("laps start")
        for lap in range(1, demo["laps"] + 1):
            for step in range(1, 5):
                targets = {d.name: corners[(corner_of[d.name] + step) % 4] for d in drones}
                res = in_parallel([lambda d=d: d.fly_to(*targets[d.name], alt_work, HEADING) for d in drones])
                for r in res:
                    check(r, event)
                event(f"lap {lap}, leg {step} done")
        event("laps end")

    except Failed:
        ok = False
        event("something failed: bringing every drone home")
        for th in outbound:      # let any launch still in progress finish or time out first
            th.join()

    # ---- 4. home one at a time at 70 m, land on own pad ---------------------
    for d in drones:
        t = d.telemetry()
        if not t.armed:
            continue
        event(f"{d.name}: return")
        sx, sy, _ = d.info.spawn_enu
        for step in (lambda: d.change_altitude(alt_back, HEADING),    # climb where it is
                     lambda: d.fly_to(sx, sy, alt_back, HEADING),     # fly home at 70 m (our route)
                     d.land_at_spawn):                                # align, LAND, disarm
            r = step()
            if not r:
                event(f"FAILED: {r.reason}")
                ok = False
                break
        t = d.telemetry()
        event(f"{d.name}: landed {math.dist((t.x, t.y), (sx, sy)):.2f} m from its spawn point, "
              f"armed {t.armed}")

    wall, sim = time.time() - wall0, fleet.sim_time() - sim0
    event(f"demo end: {'OK' if ok else 'WITH FAILURES'}; wall {wall:.0f} s, sim {sim:.1f} s")
    logger.stop.set()   # the logger writes one last row with everyone's final state
    logger.join()
    camera.close()
    with open(os.path.join(run_dir, "demo_result.json"), "w") as f:
        json.dump({"ok": ok, "wall_s": round(wall, 1), "sim_s": round(sim, 1),
                   "corner_of": corner_of, "corners": corners}, f, indent=1)
    fleet.close()
    log(f"done; results in {run_dir}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
