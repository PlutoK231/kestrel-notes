#!/usr/bin/env python3
"""
t9_climb_test.py - D64 / T9 Review 9 item 1: does the autopilot climb at 5 m/s when we command it?
Runs INSIDE the simulator container, after 'uavsim up mission/scenarios/t9_climb2.yaml' (2 drones).

    cd /workspace && source /opt/ros/humble/setup.bash
    python3 -m mission.tools.t9_climb_test [--rate 5.0] [--raise-cms 500]

The two drones fly ONE AFTER THE OTHER (they spawn 6 m apart; R_SAFE holds between airborne drones):
  drone A: the autopilot's own climb limits (read and logged first: WPNAV_SPEED_UP, PILOT_SPEED_UP, ...)
  drone B: the same flight after raising the up-speed limits at run time over MAVLink (PARAM_SET:
           WPNAV_SPEED_UP and PILOT_SPEED_UP to --raise-cms; not a kit file, gone when the run ends)
Each flight, as T9 flies its climbs (D64: every commanded climb at --rate):
  1. GUIDED, arm, take off to 3 m (T9-55's take-off guard: the autopilot climbs only that far);
  2. climb 3 -> 47 m (a spare to the ride-out layer): a target point rising at --rate (ramped at
     --accel), with the velocity fed forward - as our vertical() does;
  3. down to 20 m (the sweep height) at 2.5 m/s, hold 3 s;
  4. climb 20 -> 74 m (a tired drone to the home layer) the same way;
  5. down to 10 m, LAND, wait for disarm.
Per climb: time from the command to the top (within 1 m), our telemetry's peak and mean climb rate
between 25 % and 75 % of the climb, and the peak 3D speed. Never more than 10 m/s is commanded
(D48 g: the vertical command alone is --rate <= 10). The kit's own 10 Hz pose log is read AFTER the
run (analysis.speed_check, CLAUDE.md rule 10). Writes runs/T9_climb_<UTC>/{climb.json, telemetry.csv}.
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
import time
from datetime import datetime, timezone

from mission.fleet import Fleet, load_manifest
from mission.settings import load_config, repo_path

PARAMS = ("WPNAV_SPEED_UP", "PILOT_SPEED_UP", "WPNAV_SPEED_DN", "WPNAV_ACCEL_Z", "PILOT_ACCEL_Z",
          "PSC_JERK_Z", "ANGLE_MAX")
HEADING = 0.0


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


class Recorder:
    """Every drone's telemetry at 10 Hz (wall) into telemetry.csv, and kept for the climb numbers."""

    def __init__(self, fleet, path):
        self.fleet, self.rows, self.stop = fleet, [], threading.Event()
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["sim_s", "drone", "x", "y", "z", "vx", "vy", "vz", "mode", "armed"])
        self.th = threading.Thread(target=self.run, daemon=True)

    def run(self):
        while not self.stop.is_set():
            for n in self.fleet.names:
                d = self.fleet.drone(n)
                t = d.telemetry()
                row = (round(d.sim_time(), 3), n, round(t.x, 3), round(t.y, 3), round(t.z, 3),
                       round(t.vx, 3), round(t.vy, 3), round(t.vz, 3), t.mode, int(t.armed))
                self.rows.append(row)
                self.w.writerow(row)
            time.sleep(0.1)

    def close(self):
        self.stop.set()
        self.th.join(timeout=2)
        self.f.close()


def climb(d, z_top, rate, accel, timeout_s=120.0):
    """Command a climb to z_top as T9 does: a target point rising at `rate` (ramped up at `accel`,
    slowed at the top), velocity fed forward, at 10 Hz. Returns (sim seconds to within 1 m of the
    top, the command's start sim time)."""
    t0 = d.sim_time()
    t = d.telemetry()
    x, y, z0 = t.x, t.y, t.z
    zc, v = z0, 0.0
    last = t0
    while True:
        now = d.sim_time()
        dt, last = max(0.0, now - last), now
        left = z_top - zc
        v_stop = math.sqrt(max(0.0, 2.0 * accel * left))       # slow down for the top
        v = min(rate, v + accel * dt, v_stop)
        zc = min(z_top, zc + v * dt)
        d.send_target(x, y, zc, HEADING, velocity=(0.0, 0.0, v if zc < z_top else 0.0))
        if d.telemetry().z >= z_top - 1.0:
            return now - t0, t0
        if now - t0 > timeout_s:
            return None, t0
        time.sleep(0.1)


def descend(d, z_to, rate=2.5, hold_s=3.0):
    t = d.telemetry()
    x, y, zc = t.x, t.y, t.z
    last = d.sim_time()
    while d.telemetry().z > z_to + 0.5:
        now = d.sim_time()
        zc = max(z_to, zc - rate * (now - last))
        last = now
        d.send_target(x, y, zc, HEADING, velocity=(0.0, 0.0, -rate if zc > z_to else 0.0))
        time.sleep(0.1)
    end = d.sim_time() + hold_s
    while d.sim_time() < end:
        d.send_target(x, y, z_to, HEADING)
        time.sleep(0.1)


def stats(rows, name, t_a, t_b, z_from, z_to):
    """Climb numbers from our telemetry between sim times t_a and t_b."""
    seg = [r for r in rows if r[1] == name and t_a <= r[0] <= t_b]
    if not seg:
        return {}
    lo, hi = z_from + 0.25 * (z_to - z_from), z_from + 0.75 * (z_to - z_from)
    mid = [r for r in seg if lo <= r[4] <= hi]
    out = {"peak_vz_mps": round(max(r[7] for r in seg), 2),
           "peak_3d_mps": round(max(math.sqrt(r[5] ** 2 + r[6] ** 2 + r[7] ** 2) for r in seg), 2)}
    if len(mid) >= 2:
        out["mean_vz_mid_mps"] = round((mid[-1][4] - mid[0][4]) / max(1e-6, mid[-1][0] - mid[0][0]), 2)
    return out


def fly(d, rec, rate, accel, label):
    res = {"drone": d.name, "label": label, "params_before": {}}
    for p in PARAMS:
        res["params_before"][p] = d.get_param(p)
    log(f"{d.name} ({label}) params: {res['params_before']}")
    for step in (d.set_guided, d.arm, lambda: d.takeoff(d.info.spawn_enu[2] + 3.0)):
        r = step()
        log(r.reason)
        if not r:
            res["error"] = r.reason
            return res
    pad_z = d.info.spawn_enu[2]
    legs = []
    for z_from, z_to, what in ((pad_z + 3.0, pad_z + 47.0, "spare: take-off guard 3 m -> 47 m"),
                               (None, None, "down to 20 m"),
                               (pad_z + 20.0, pad_z + 74.0, "tired drone: 20 m -> 74 m")):
        if z_from is None:
            descend(d, pad_z + 20.0)
            continue
        secs, t0 = climb(d, z_to, rate, accel)
        leg = {"what": what, "from_m": round(z_from - pad_z, 1), "to_m": round(z_to - pad_z, 1),
               "commanded_mps": rate, "seconds_to_top": None if secs is None else round(secs, 2),
               "ideal_s": round((z_to - z_from) / rate + rate / accel, 2)}
        leg.update(stats(rec.rows, d.name, t0, t0 + (secs or 120.0), z_from, z_to))
        legs.append(leg)
        log(f"{d.name}: {what}: {leg}")
        end = d.sim_time() + 3.0
        while d.sim_time() < end:
            t = d.telemetry()
            d.send_target(t.x, t.y, z_to, HEADING)
            time.sleep(0.1)
    res["legs"] = legs
    descend(d, pad_z + 10.0, hold_s=1.0)
    for step in (lambda: d.set_mode("LAND"), d.wait_disarmed):
        r = step()
        log(r.reason)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rate", type=float, default=5.0, help="commanded climb rate, m/s (D64: 5)")
    ap.add_argument("--accel", type=float, default=2.5, help="ramp of the climb command, m/s^2")
    ap.add_argument("--raise-cms", type=float, default=500.0, help="drone B: WPNAV/PILOT_SPEED_UP, cm/s")
    a = ap.parse_args()
    assert a.rate <= 10.0                                    # D48 g
    cfg = load_config()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_dir = repo_path(os.path.join("runs", f"T9_climb_{stamp}"))
    os.makedirs(run_dir, exist_ok=True)
    fleet = Fleet(load_manifest(cfg["manifest"]), cfg)
    r = fleet.connect_all()
    log(r.reason)
    if not r:
        return 1
    rec = Recorder(fleet, os.path.join(run_dir, "telemetry.csv"))
    rec.th.start()
    names = list(fleet.names)[:2]
    out = {"rate_mps": a.rate, "accel_mps2": a.accel, "run_dir": os.path.relpath(run_dir, repo_path(".")),
           "flights": []}
    try:
        A, B = fleet.drone(names[0]), fleet.drone(names[1])
        out["flights"].append(fly(A, rec, a.rate, a.accel, "autopilot defaults"))
        for p in ("WPNAV_SPEED_UP", "PILOT_SPEED_UP"):
            r = B.set_param(p, a.raise_cms)
            log(r.reason)
        out["flights"].append(fly(B, rec, a.rate, a.accel, f"up-speed limits raised to {a.raise_cms:g} cm/s"))
    finally:
        rec.close()
        json.dump(out, open(os.path.join(run_dir, "climb.json"), "w"), indent=1)
        log(f"wrote {os.path.join(run_dir, 'climb.json')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
