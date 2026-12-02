#!/usr/bin/env python3
"""
t9_speed_test.py - D67 / T9 Review 12 item 4: does the autopilot climb AND descend at 7 m/s when we
command it, how far does it overshoot, how far does it need to stop from 7 m/s vertically, and what is
the peak 3D speed when 7 m/s vertical is combined with ~7 m/s horizontal (3D <= 10)?
Runs INSIDE the simulator container, after 'uavsim up mission/scenarios/t9_climb2.yaml' (2 drones).

    cd /workspace && source /opt/ros/humble/setup.bash
    python3 -m mission.tools.t9_speed_test [--vrate 7.0] [--hrate 7.0] [--raise-cms 700]

The two drones fly ONE AFTER THE OTHER (6 m apart at spawn; R_SAFE holds between airborne drones):
  drone A: the autopilot's own limits (read and logged first);
  drone B: the same flight after raising the autopilot's up/down speed limits at run time over MAVLink
           (PARAM_SET WPNAV_SPEED_UP/DN, PILOT_SPEED_UP/DN to --raise-cms; not a kit file).
Each flight (every leg is a target point moving on a straight line, ramped at --accel, with the velocity
fed forward at 10 Hz - as our own flight code commands transit legs):
  1. GUIDED, arm, the autopilot's take-off to 3 m (T9-55's guard);
  2. climb 3 -> 47 m at --vrate (a spare to the ride-out layer);
  3. descend 47 -> 20 m at --vrate;
  4. climb 20 -> 74 m at --vrate (a tired drone to the home layer);
  5. BRAKE DOWN: descend from 74 m at --vrate towards 20 m, and at 55 m switch to a hold at the point
     reached (as a run-time safety hold does): how far and how long until it stops;
  6. BRAKE UP: climb at --vrate towards 74 m, hold at 65 m the same way;
  7. DIAGONAL: --hrate east while descending at --vrate (3D speed capped at 10.0), 60 -> 25 m;
     then back west at the same height at 5 m/s;
  8. descend to 10 m at --vrate (the undershoot under 10 m is measured), then 10 -> 3 m at --vrate only
     if that undershoot was under 1.5 m (else at 2.5 m/s), then LAND (the autopilot's last 3 m).
Never more than 10 m/s is commanded (D48 g): every leg's 3D speed is capped at 10.0.
The kit's own 10 Hz pose log is read AFTER the run (analysis.speed_check, CLAUDE.md rule 10).
Writes runs/T9_speed_<UTC>/{speed.json, telemetry.csv}.
"""
import argparse
import json
import math
import os
import sys
import time
from datetime import datetime, timezone

from mission.fleet import Fleet, load_manifest
from mission.settings import load_config, repo_path
from mission.tools.t9_climb_test import PARAMS, Recorder, log

HEADING = 0.0
MAX_3D = 10.0                                                # D48 g


def leg(d, rec, to, hrate, vrate, accel, stop_at_z=None, timeout_s=150.0):
    """Fly a straight leg to `to` (x, y, z): the target point moves along the line at a speed that
    keeps horizontal <= hrate, vertical <= vrate and 3D <= 10, ramped up and down at `accel`, with the
    velocity fed forward. stop_at_z: when the drone passes that height, switch to a HOLD at the point
    reached (a brake test). Returns numbers from our telemetry."""
    t = d.telemetry()
    p0 = (t.x, t.y, t.z)
    dx, dy, dz = (to[0] - p0[0], to[1] - p0[1], to[2] - p0[2])
    L = math.sqrt(dx * dx + dy * dy + dz * dz)
    if L < 0.5:
        return {}
    h = math.hypot(dx, dy) / L                                # share of the leg that is horizontal
    v_ = abs(dz) / L
    vmax = MAX_3D
    if h > 1e-6:
        vmax = min(vmax, hrate / h)
    if v_ > 1e-6:
        vmax = min(vmax, vrate / v_)
    u = (dx / L, dy / L, dz / L)
    s, v = 0.0, 0.0
    t0 = last = d.sim_time()
    out = {"from": [round(c, 1) for c in p0], "to": [round(c, 1) for c in to], "speed_cmd_mps": round(vmax, 2),
           "v_cmd_mps": round(vmax * v_, 2), "h_cmd_mps": round(vmax * h, 2)}
    t_arrive = None
    while True:
        now = d.sim_time()
        dt, last = max(0.0, now - last), now
        v_stop = math.sqrt(max(0.0, 2.0 * accel * (L - s)))
        v = min(vmax, v + accel * dt, v_stop)
        s = min(L, s + v * dt)
        tgt = (p0[0] + u[0] * s, p0[1] + u[1] * s, p0[2] + u[2] * s)
        vel = (u[0] * v, u[1] * v, u[2] * v) if s < L else (0.0, 0.0, 0.0)
        d.send_target(*tgt, HEADING, velocity=vel)
        tz = d.telemetry().z
        if stop_at_z is not None and ((dz < 0 and tz <= stop_at_z) or (dz > 0 and tz >= stop_at_z)):
            out.update(brake(d, rec, dz))
            out["seconds"] = round(d.sim_time() - t0, 2)
            return out
        tt = d.telemetry()
        if t_arrive is None and math.dist((tt.x, tt.y, tt.z), to) <= 1.0:
            t_arrive = now - t0
        if s >= L and (t_arrive is not None or now - t0 > timeout_s):
            break
        if now - t0 > timeout_s:
            break
        time.sleep(0.1)
    # settle 4 s on the end point and measure the overshoot past it (vertical)
    end = d.sim_time() + 4.0
    zs = []
    while d.sim_time() < end:
        d.send_target(*to, HEADING)
        zs.append(d.telemetry().z)
        time.sleep(0.1)
    over = (max(zs) - to[2]) if dz > 0 else (to[2] - min(zs))
    out.update({"seconds_to_1m": None if t_arrive is None else round(t_arrive, 2),
                "ideal_s": round(L / vmax + vmax / accel, 2),
                "overshoot_m": round(max(0.0, over), 2)})
    out.update(seg_stats(rec.rows, d.name, t0, d.sim_time(), p0[2], to[2]))
    return out


def brake(d, rec, dz):
    """Hold at the point reached (what a run-time safety hold does) and measure the stop: distance
    travelled vertically after the hold command until |vz| < 0.3 m/s, and the time."""
    t = d.telemetry()
    hold = (t.x, t.y, t.z)
    t0, z0, vz0 = d.sim_time(), t.z, t.vz
    zs = []
    t_stop = None
    while d.sim_time() - t0 < 8.0:
        d.send_target(*hold, HEADING)
        tt = d.telemetry()
        zs.append(tt.z)
        if t_stop is None and abs(tt.vz) < 0.3 and d.sim_time() - t0 > 0.3:
            t_stop = d.sim_time() - t0
        time.sleep(0.1)
    far = (min(zs) - z0) if dz < 0 else (max(zs) - z0)
    return {"brake_at_z": round(z0, 2), "vz_at_hold_mps": round(vz0, 2),
            "brake_distance_m": round(abs(far), 2), "brake_seconds": None if t_stop is None else round(t_stop, 2),
            "back_at_hold_err_m": round(zs[-1] - z0, 2)}


def seg_stats(rows, name, t_a, t_b, z_from, z_to):
    seg = [r for r in rows if r[1] == name and t_a <= r[0] <= t_b]
    if not seg:
        return {}
    out = {"peak_vz_mps": round(max(abs(r[7]) for r in seg), 2),
           "peak_h_mps": round(max(math.hypot(r[5], r[6]) for r in seg), 2),
           "peak_3d_mps": round(max(math.sqrt(r[5] ** 2 + r[6] ** 2 + r[7] ** 2) for r in seg), 2)}
    if abs(z_to - z_from) > 5:
        lo, hi = sorted((z_from + 0.25 * (z_to - z_from), z_from + 0.75 * (z_to - z_from)))
        mid = [r for r in seg if lo <= r[4] <= hi]
        if len(mid) >= 2:
            out["mean_vz_mid_mps"] = round((mid[-1][4] - mid[0][4]) / max(1e-6, mid[-1][0] - mid[0][0]), 2)
    return out


def fly(d, rec, a, label):
    res = {"drone": d.name, "label": label, "params_before": {p: d.get_param(p) for p in PARAMS}}
    log(f"{d.name} ({label}) params: {res['params_before']}")
    for step in (d.set_guided, d.arm, lambda: d.takeoff(d.info.spawn_enu[2] + 3.0)):
        r = step()
        log(r.reason)
        if not r:
            res["error"] = r.reason
            return res
    x0, y0, pz = d.info.spawn_enu
    V, H, A = a.vrate, a.hrate, a.accel
    legs = []

    def go(what, to, hrate=H, vrate=V, **kw):
        r = leg(d, rec, to, hrate, vrate, A, **kw)
        r["what"] = what
        legs.append(r)
        log(f"{d.name}: {what}: {r}")
        return r

    go("climb 3 -> 47 m", (x0, y0, pz + 47))
    go("descend 47 -> 20 m", (x0, y0, pz + 20))
    go("climb 20 -> 74 m", (x0, y0, pz + 74))
    go("BRAKE DOWN: descend from 74 m, hold at 55 m", (x0, y0, pz + 20), stop_at_z=pz + 55)
    go("back to 30 m", (x0, y0, pz + 30), vrate=2.5)
    go("BRAKE UP: climb from 30 m, hold at 65 m", (x0, y0, pz + 74), stop_at_z=pz + 65)
    go("to 60 m", (x0, y0, pz + 60), vrate=2.5)
    go("DIAGONAL: east while descending 60 -> 25 m", (x0 + 45.0, y0, pz + 25))
    go("back west at 25 m", (x0, y0, pz + 25), hrate=5.0)
    r = go("descend 25 -> 10 m", (x0, y0, pz + 10))
    low_rate = V if (r.get("overshoot_m") or 99) < 1.5 else 2.5
    go(f"descend 10 -> 3 m at {low_rate:g}", (x0, y0, pz + 3), vrate=low_rate)
    res["legs"] = legs
    t_land = d.sim_time()
    for step in (lambda: d.set_mode("LAND"), d.wait_disarmed):
        r = step()
        log(r.reason)
    res["land_last_3m_s"] = round(d.sim_time() - t_land, 2)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vrate", type=float, default=7.0, help="commanded climb/descent rate, m/s (D67: 7)")
    ap.add_argument("--hrate", type=float, default=7.0, help="horizontal rate on the diagonal leg, m/s")
    ap.add_argument("--accel", type=float, default=2.5, help="ramp of every leg, m/s^2")
    ap.add_argument("--raise-cms", type=float, default=700.0, help="drone B: up/down speed limits, cm/s")
    a = ap.parse_args()
    assert a.vrate <= MAX_3D and a.hrate <= MAX_3D                  # D48 g
    cfg = load_config()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_dir = repo_path(os.path.join("runs", f"T9_speed_{stamp}"))
    os.makedirs(run_dir, exist_ok=True)
    fleet = Fleet(load_manifest(cfg["manifest"]), cfg)
    r = fleet.connect_all()
    log(r.reason)
    if not r:
        return 1
    rec = Recorder(fleet, os.path.join(run_dir, "telemetry.csv"))
    rec.th.start()
    names = list(fleet.names)[:2]
    out = {"vrate_mps": a.vrate, "hrate_mps": a.hrate, "accel_mps2": a.accel,
           "run_dir": os.path.relpath(run_dir, repo_path(".")), "flights": []}
    try:
        A, B = fleet.drone(names[0]), fleet.drone(names[1])
        out["flights"].append(fly(A, rec, a, "autopilot defaults"))
        for p in ("WPNAV_SPEED_UP", "PILOT_SPEED_UP", "WPNAV_SPEED_DN", "PILOT_SPEED_DN"):
            log(B.set_param(p, a.raise_cms).reason)
        out["flights"].append(fly(B, rec, a, f"up/down speed limits raised to {a.raise_cms:g} cm/s"))
    finally:
        rec.close()
        json.dump(out, open(os.path.join(run_dir, "speed.json"), "w"), indent=1)
        log(f"wrote {os.path.join(run_dir, 'speed.json')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
