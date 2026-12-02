#!/usr/bin/env python3
"""
t12_stop_test.py - T12 Review 3: how hard can the REAL drone stop? (the brake's look-ahead needs it)
Runs INSIDE the simulator container after 'uavsim up mission/scenarios/t12_speed3.yaml'. The three drones
fly one after another along +x, speeding up at 2.5 m/s^2 to --speed; after 250 m of cruise the tool's
governor brakes (SpeedGovernor.brake, the same brake the mission uses) at --stop-accel m/s^2 until the
drone stands. Measured later from the kit's 10 Hz pose log by t12_stop_score. One call = one speed and
one brake. Writes runs/T12_stop_<UTC>/stop_test.json (the moment the brake started, per drone).
"""
import argparse
import copy
import json
import math
import os
import sys
import time
from datetime import datetime, timezone

from mission.fleet import Fleet, SpeedGovernor, load_manifest
from mission.settings import load_config, repo_path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=float, required=True)
    ap.add_argument("--stop-accel", type=float, required=True)
    ap.add_argument("--accel", type=float, default=2.5, help="speeding up, m/s^2")
    a = ap.parse_args()
    cfg = copy.deepcopy(load_config())
    cfg["mission"]["speed_ceiling_mps"] = a.speed
    cfg["speed_limit_mps"] = a.speed
    cfg["accel_mps2"] = max(a.accel, a.stop_accel)          # the governor's acceleration cap
    fleet = Fleet(load_manifest(cfg["manifest"]), cfg)
    print(fleet.connect_all().reason)
    fleet.sync_clocks()
    out = {"speed_mps": a.speed, "stop_accel_mps2": a.stop_accel, "drones": {}}
    for k, name in enumerate(fleet.names):
        d = fleet.drone(name)
        px, py, pz = d.info.spawn_enu[:3]
        gov = SpeedGovernor.from_config(d, d.common_time, cfg)
        d.set_guided()
        d.arm()
        print(name, d.takeoff(pz + 40.0).reason)
        t0, s, v, last = d.common_time(), 0.0, 0.0, d.common_time()
        x0, stop_t, v_at = d.telemetry().x, None, None
        while True:
            now = d.common_time()
            if now - last < 0.1:
                time.sleep(0.02)
                continue
            dt, last = now - last, now
            t = d.telemetry()
            if stop_t is None:
                v = min(a.speed, v + a.accel * dt)
                s += v * dt
                gov.send(x0 + s, py, pz + 40.0, velocity=(v, 0.0, 0.0), acceleration=(a.accel if v < a.speed else 0.0, 0.0))
                if v >= a.speed and s > 250.0:
                    stop_t, v_at = now, math.hypot(t.vx, t.vy)
                    # the brake itself ramps the commanded velocity down at the governor's acceleration cap
                    gov.accel = gov.accel0 = a.stop_accel
            else:
                gov.brake()
                if math.hypot(t.vx, t.vy) < 0.15 and now - stop_t > 3.0:
                    break
            if now - t0 > 120.0:
                print("timeout")
                break
        tt = d.telemetry()
        out["drones"][name] = {"brake_sim_s": stop_t, "telemetry_speed_at_brake_mps": round(v_at or -1, 2)}
        print(name, out["drones"][name], "stopped at", round(tt.x, 1))
        # fly back slowly to the pad and land
        while abs(d.telemetry().x - px) > 3.0 or abs(d.telemetry().y - py) > 1.0:
            t = d.telemetry()
            dx = max(-16.0, min(16.0, px - t.x))
            gov.accel = gov.accel0 = a.accel
            gov.send(t.x + dx * 0.5, py, pz + 40.0, velocity=(dx * 0.5, 0.0, 0.0), acceleration=(0.0, 0.0))
            time.sleep(0.1)
        d.set_mode("LAND")
        d.wait_disarmed()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_dir = repo_path(os.path.join("runs", f"T12_stop_{stamp}"))
    os.makedirs(run_dir, exist_ok=True)
    json.dump(out, open(os.path.join(run_dir, "stop_test.json"), "w"), indent=1)
    print("wrote", run_dir)


if __name__ == "__main__":
    sys.exit(main())
