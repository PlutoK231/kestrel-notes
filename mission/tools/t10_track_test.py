#!/usr/bin/env python3
"""
t10_track_test.py - T10 Review 2 item 3c: how well does the REAL autopilot follow a conductor TRACK?
Runs INSIDE the simulator container, after 'uavsim up mission/scenarios/t10_track4.yaml' (4
camera-off lab drones). Started by tools/t10/track_test.sh.

Every drone flies the same kind of flight a conductor drone flies, on its own track, streamed as
the conductor streams it (a TRACK of 13 points 0.5 s apart, a new one every sim second, taken by
Dev 2's Follower) and commanded as ConductorDrone commands it (ARM flag -> GUIDED + arm; the
take-off command takeoff_lead_s before the track leaves the pad; then position + velocity +
acceleration targets at 10 Hz through the speed governor, 10 m/s cap). The phases:

    lift-off  pad -> take-off height          climb     up to the OUT layer (47 m) at 5 m/s
    corridor  a straight leg at 9.5 m/s       ride      a curving leg at up to 9.5 m/s
    down      47 -> 20 m at the descent rate  beside    standing at 20 m
    slide     27 m sideways (slide speed)     climb-out 20 -> 74 m at 5 m/s
    home      back at 74 m at 9.5 m/s         descent   74 -> 3 m over the pad, then LAND

The drones start --stagger s apart and fan out to tracks 30 m apart; before anything flies the
tool checks its own tracks: every airborne pair >= R_SAFE + the plan margin, every point inside
the V corridor, no speed over the limits. Never more than 10 m/s is commanded (D48 g).

Measured, from our telemetry at 10 Hz: the distance between where each drone is and where its
track says it should be, by phase (p50 / p99 / max); the delay from the take-off command to
leaving the pad; the peak speed. The kit's own pose log is read AFTER the run (rule 10).
Writes runs/T10_track_<UTC>/{track_test.json, telemetry.csv}.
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

import numpy as np

from mission.agents.follower import AIRBORNE_Z, Follower
from mission.conductor.geometry import conductor_cfg
from mission.fleet import Fleet, SpeedGovernor, load_manifest
from mission.mission_plan import start_stop_distance, start_stop_time
from mission.safety import CorridorFence
from mission.settings import load_config, load_params, repo_path
from mission.swaps import SwapCfg

DT = 0.5                 # the conductor's grid
K = 13                   # points per TRACK (6 s)


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def build_track(pad, k, n, T, v, a, climb, descent, slide_v, heights, x_mouth, takeoff_alt):
    """One drone's whole flight on the 0.5 s grid from sim time 0 (relative): returns
    (ts, P (m, 3), phase list, land index). Heights are above the pad."""
    out_alt, work_alt, home_alt, land_from = heights
    px, py, pz = pad
    yk = (k - (n - 1) / 2.0) * 30.0                     # its own track in the forest, 30 m apart
    y_c = 12.0 if k % 2 == 0 else -12.0                 # the corridor track (design: y = +-12)
    segs = []                                           # (duration, fn(tau) -> (x, y, h), phase)

    def vert(x, y, h0, h1, rate, phase):
        d = abs(h1 - h0)
        dur = start_stop_time(d, rate, a, a)
        sgn = 1.0 if h1 >= h0 else -1.0
        segs.append((dur, lambda tau, x=x, y=y: (x, y, h0 + sgn * start_stop_distance(tau, d, rate, a, a)), phase))

    def leg(p, q, h, speed, phase, curve=None):
        d = math.dist(p, q)
        dur = start_stop_time(d, speed, a, a)

        def f(tau):
            s = start_stop_distance(tau, d, speed, a, a) / d
            x, y = p[0] + (q[0] - p[0]) * s, p[1] + (q[1] - p[1]) * s
            if curve:                                   # a smooth swing to the side and back
                y += curve * math.sin(math.pi * s) ** 2
            return x, y, h
        segs.append((dur, f, phase))

    def hold(x, y, h, dur, phase):
        segs.append((dur, lambda tau: (x, y, h), phase))

    mouth = (x_mouth, y_c)
    far = (x_mouth + 220.0, yk)
    side = (far[0], far[1] + (27.0 if k >= n / 2 else -27.0))
    vert(px, py, 0.0, takeoff_alt, climb, "lift-off")
    vert(px, py, takeoff_alt, out_alt, climb, "climb")
    leg((px, py), mouth, out_alt, v, "corridor")
    leg(mouth, far, out_alt, 0.93 * v, "ride", curve=12.0)
    vert(far[0], far[1], out_alt, work_alt, descent, "down")
    hold(far[0], far[1], work_alt, 6.0, "beside")
    leg(far, side, work_alt, slide_v, "slide")
    hold(side[0], side[1], work_alt, 6.0, "beside")
    vert(side[0], side[1], work_alt, home_alt, climb, "climb-out")
    leg(side, (x_mouth, -y_c), home_alt, v, "home")
    leg((x_mouth, -y_c), (px, py), home_alt, v, "home")
    hold(px, py, home_alt, 4.0, "hold")
    vert(px, py, home_alt, land_from, descent, "descent")
    total = sum(s[0] for s in segs)
    m = int(math.ceil((T + total) / DT)) + 2 * K
    ts = np.arange(m) * DT
    P = np.zeros((m, 3))
    ph = []
    land_i = None
    for i, t in enumerate(ts):
        tau = t - T
        if tau < 0:
            P[i] = (px, py, pz)
            ph.append("pad")
            continue
        for dur, f, name in segs:
            if tau <= dur:
                x, y, h = f(tau)
                P[i] = (x, y, pz + h)
                ph.append(name)
                break
            tau -= dur
        else:
            P[i] = (px, py, pz + land_from)
            ph.append("LAND")
            if land_i is None:
                land_i = i
    return ts, P, ph, land_i


class Recorder:
    def __init__(self, path):
        self.rows = []
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["sim_s", "drone", "x", "y", "z", "vx", "vy", "vz", "tx", "ty", "tz", "err_m", "phase", "mode"])
        self.lock = threading.Lock()

    def add(self, row):
        with self.lock:
            self.rows.append(row)
            self.w.writerow(row)

    def close(self):
        self.f.close()


def fly(d, k, cfg, plan, t0, rec, res, a):
    """One drone: the conductor's stream and ConductorDrone's flying, on this drone's track."""
    ts, P, ph, land_i = plan
    name = d.name
    gov = SpeedGovernor.from_config(d, d.common_time, cfg)
    cc = cfg["conductor"]
    gov.set_vertical_limits(speed_mps=float(cc.get("vertical_max_mps", 5.0)), accel_mps2=float(cc.get("vertical_accel_mps2", 2.5)))
    lead = float(cc.get("takeoff_lead_s", 5.1)) if a.takeoff_lead is None else a.takeoff_lead
    f = Follower(name, on_ground=True)
    seq, next_send, ready, cmd_t, off_t, landed_t = 0, -1e9, False, None, None, None
    pz = d.info.spawn_enu[2]
    T_lift = float(ts[next(i for i, x in enumerate(ph) if x != "pad")])
    # the last drone is armed much earlier, to measure the autopilot's own disarm on the pad
    arm_ahead = a.arm_early if k == a.early_drone else float(cc["prep_lead_s"])
    out = res[name] = {"takeoff_lead_s": lead, "arm_ahead_s": arm_ahead}
    armed_t = None
    while True:
        now = d.common_time()
        if now is None:
            time.sleep(0.02)
            continue
        rel = now - t0
        if rel >= next_send:                              # the conductor's stream: one TRACK per sim second
            i = max(0, min(len(ts) - K, int(math.floor(rel / DT))))
            pts = P[i:i + K]
            lk = (land_i - i) if (land_i is not None and 0 <= land_i - i < K) else (0 if land_i is not None and land_i < i else None)
            seq += 1
            if not (a.loss and (seq * 7919 + k * 104729) % 100 < a.loss):      # (a fixed pattern of lost TRACKs)
                # the ARM flag as the conductor sets it: from arm_ahead s before the track leaves the pad
                f.on_track({"seq": seq, "t_start": t0 + ts[i], "dt": DT, "points": pts.copy(),
                            "arm": pts[0, 2] <= pz + AIRBORNE_Z and rel >= T_lift - arm_ahead, "land_k": lk})
            next_send = math.floor(rel) + 1.0
        t = d.telemetry()
        s = f.sample(now)
        tgt = s[0] if s is not None else np.array((t.x, t.y, t.z))
        i_now = max(0, min(len(ts) - 1, int(round(rel / DT))))
        if f.on_ground:
            pos, _v, _a, mode = f.step(now)
            if mode != "idle":
                if not ready:
                    t_a = d.common_time()
                    for step in (d.set_guided, d.arm):
                        r = step()
                        log(f"{name}: {r.reason}")
                    ready = True
                    armed_t = d.common_time()
                    out["arm_took_s"] = round(armed_t - t_a, 2)
                elif armed_t is not None and "disarmed_itself_after_s" not in out and not d.telemetry().armed:
                    out["disarmed_itself_after_s"] = round(d.common_time() - armed_t, 2)
                    log(f"{name}: the autopilot disarmed itself on the pad {out['disarmed_itself_after_s']} s after arming")
                ahead = f.sample(now + lead)
                if ahead is not None and ahead[0][2] > pz + AIRBORNE_Z:
                    if not d.telemetry().armed:           # (disarmed while waiting: arm again, and measure it)
                        t_a = d.common_time()
                        r = d.arm()
                        out["rearm_took_s"] = round(d.common_time() - t_a, 2)
                        log(f"{name}: re-armed in {out['rearm_took_s']} s: {r.reason}")
                    cmd_t = d.common_time()
                    log(f"{name}: take-off command at {cmd_t - t0:.1f}")
                    th = threading.Thread(target=lambda: d.takeoff(pz + a.takeoff_alt), daemon=True)
                    th.start()                            # (takeoff() waits for the height; we keep measuring)
                    while d.telemetry().z < pz + 0.3 and d.common_time() - cmd_t < 30.0:
                        time.sleep(0.01)
                    if d.telemetry().z < pz + 0.3:
                        out["error"] = "did not leave the pad in 30 s"
                        log(f"{name}: {out['error']}")
                        return
                    off_t = d.common_time()
                    out.update(takeoff_cmd_rel_s=round(cmd_t - t0, 2), left_pad_after_s=round(off_t - cmd_t, 2),
                               track_left_pad_rel_s=None)
                    th.join(timeout=30)
                    out["takeoff_done_after_s"] = round(d.common_time() - cmd_t, 2)
                    f.on_ground = False
        else:
            pos, vel, acc, mode = f.step(now)
            if mode == "land":
                if landed_t is None:
                    landed_t = now
                    log(f"{name}: LAND at {rel:.1f}")
                    d.set_mode("LAND")
                if not d.telemetry().armed:
                    out["land_s"] = round(d.common_time() - landed_t, 2)
                    log(f"{name}: landed, LAND took {out['land_s']} s")
                    return
            elif pos is not None:
                gov.send(float(pos[0]), float(pos[1]), float(pos[2]), velocity=tuple(float(c) for c in vel),
                         acceleration=tuple(float(c) for c in acc[:2]))
        t = d.telemetry()
        err = float(np.linalg.norm(np.array((t.x, t.y, t.z)) - tgt)) if not f.on_ground or off_t else 0.0
        rec.add((round(now - t0, 3), name, round(t.x, 3), round(t.y, 3), round(t.z, 3), round(t.vx, 3), round(t.vy, 3),
                 round(t.vz, 3), round(float(tgt[0]), 3), round(float(tgt[1]), 3), round(float(tgt[2]), 3), round(err, 3),
                 "LAND" if landed_t else ph[i_now], t.mode))
        time.sleep(0.1 * a.wall_per_sim)
        if rel > ts[-1] + 120.0:
            out["error"] = "timeout"
            return


def pct(v, q):
    return round(float(np.percentile(v, q)), 2) if len(v) else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stagger", type=float, default=60.0, help="s between the drones' lift-offs")
    ap.add_argument("--takeoff-alt", type=float, default=2.0)
    ap.add_argument("--takeoff-lead", type=float, default=None, help="s; default conductor.takeoff_lead_s (5.1)")
    ap.add_argument("--arm-early", type=float, default=45.0, help="s before lift-off that drone --early-drone is armed")
    ap.add_argument("--early-drone", type=int, default=3, help="index of the drone armed early (-1 = none)")
    ap.add_argument("--loss", type=int, default=0, help="per cent of TRACKs dropped (fixed pattern)")
    ap.add_argument("--wall-per-sim", type=float, default=1.0, help="wall s per sim s (the loop's 10 Hz)")
    a = ap.parse_args()
    cfg = conductor_cfg(load_config())                  # mode conductor: the V at 100 m, the layers
    params = load_params(cfg["params_file"])
    cc = cfg["conductor"]
    sc = SwapCfg(cfg, params)                           # T9's flight numbers (layers, climb, descent, slide)
    v = min(float(cc["smooth_v_mps"]), float(cfg["mission"]["speed_ceiling_mps"]))
    assert v <= 10.0                                     # D48 g
    heights = (sc.out_alt, sc.alt, sc.back_alt, sc.land_from)
    climb, descent, slide_v = sc.climb, sc.descent, sc.slide_v
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_dir = repo_path(os.path.join("runs", f"T10_track_{stamp}"))
    os.makedirs(run_dir, exist_ok=True)
    fleet = Fleet(load_manifest(cfg["manifest"]), cfg)
    r = fleet.connect_all()
    log(r.reason)
    if not r:
        return 1
    offs, rate = fleet.sync_clocks()
    log(f"clocks synced; sim rate {rate}")
    names = list(fleet.names)
    n = len(names)
    x_mouth = float(cfg["geofence"]["v"]["edge_x"])
    plans = {}
    for k, nm in enumerate(names):
        pad = tuple(float(c) for c in fleet.drone(nm).info.spawn_enu[:3])
        plans[nm] = build_track(pad, k, n, 20.0 + k * a.stagger, v, float(cfg["accel_mps2"]), climb, descent, slide_v,
                                heights, x_mouth, a.takeoff_alt)
    # --- the tool's own check of its tracks (as the conductor's check would): separation, fence, speeds
    m = max(len(p[0]) for p in plans.values())
    A = np.stack([np.vstack([p[1], np.repeat(p[1][-1:], m - len(p[1]), axis=0)]) for p in plans.values()], axis=1)
    pz = np.array([fleet.drone(nm).info.spawn_enu[2] for nm in names])
    air = A[:, :, 2] > pz[None, :] + AIRBORNE_Z
    air &= ~np.stack([np.array([ph == "LAND" for ph in p[2]] + [True] * (m - len(p[2]))) for p in plans.values()], axis=1)
    dmin = math.inf
    for i in range(n - 1):
        dd = np.linalg.norm(A[:, i + 1:] - A[:, i:i + 1], axis=2)
        dd = np.where(air[:, i:i + 1] & air[:, i + 1:], dd, np.inf)
        dmin = min(dmin, float(dd.min()))
    sep = float(params["R_SAFE"]) + float(cc["margin_m"])
    return_code = 0
    fence = CorridorFence.from_config(cfg)
    depth = round(min(fence.depth(float(x), float(y)) for p in plans.values() for (x, y, z), ph in zip(p[1], p[2]) if ph != "pad"), 1)
    vmax = max(float(np.linalg.norm(np.diff(p[1], axis=0), axis=1).max()) / DT for p in plans.values())
    log(f"track self-check: closest airborne pair {dmin:.1f} m (need {sep:.0f}), fence depth {depth}, top track speed {vmax:.2f} m/s")
    out = {"run_dir": os.path.relpath(run_dir, repo_path(".")), "drones": n, "sim_rate": rate, "stagger_s": a.stagger,
           "track_loss_pct": a.loss, "self_check": {"closest_pair_m": round(dmin, 1), "fence_depth_m": depth, "track_vmax_mps": round(vmax, 2)},
           "per_drone": {}}
    if dmin < sep or vmax > 10.0 or (depth is not None and depth < 1.0):
        log("the tool's own tracks fail its check: nothing flies")
        json.dump(out, open(os.path.join(run_dir, "track_test.json"), "w"), indent=1)
        return 2
    rec = Recorder(os.path.join(run_dir, "telemetry.csv"))
    t0 = fleet.sim_time() + 5.0
    ths = [threading.Thread(target=fly, args=(fleet.drone(nm), k, cfg, plans[nm], t0, rec, out["per_drone"], a), daemon=True)
           for k, nm in enumerate(names)]
    try:
        for th in ths:
            th.start()
        for th in ths:
            th.join()
    finally:
        rec.close()
        rows = [r for r in rec.rows if r[12] != "pad"]
        phases = {}
        for ph in ("lift-off", "climb", "corridor", "ride", "down", "beside", "slide", "climb-out", "home", "hold", "descent", "LAND"):
            e = [r[11] for r in rows if r[12] == ph]
            phases[ph] = {"samples": len(e), "p50_m": pct(e, 50), "p99_m": pct(e, 99), "max_m": round(max(e), 2) if e else None}
        fl = [r[11] for r in rows if r[12] not in ("LAND", "lift-off")]
        out["tracking_error_by_phase"] = phases
        out["tracking_error_all_but_liftoff_and_land"] = {"p50_m": pct(fl, 50), "p99_m": pct(fl, 99), "p99_9_m": pct(fl, 99.9),
                                                          "max_m": round(max(fl), 2) if fl else None}
        sp = [math.sqrt(r[5] ** 2 + r[6] ** 2 + r[7] ** 2) for r in rows]
        out["peak_speed_telemetry_mps"] = round(max(sp), 2) if sp else None
        out["track_lag_at_leaving_pad"] = "see left_pad_after_s against takeoff_lead_s per drone"
        d = [v["left_pad_after_s"] for v in out["per_drone"].values() if "left_pad_after_s" in v]
        out["takeoff_command_to_leaving_pad_s"] = {"each": d, "median": pct(d, 50), "max": max(d) if d else None}
        json.dump(out, open(os.path.join(run_dir, "track_test.json"), "w"), indent=1)
        log(f"wrote {os.path.join(run_dir, 'track_test.json')}")
        log(json.dumps({k: out[k] for k in ("tracking_error_all_but_liftoff_and_land", "takeoff_command_to_leaving_pad_s", "peak_speed_telemetry_mps")}))
    return return_code


if __name__ == "__main__":
    sys.exit(main())
