#!/usr/bin/env python3
"""
t12_speed_test.py - T12 Rev 2 item 3: how fast does the REAL autopilot fly conductor-style tracks?
Runs INSIDE the simulator container after 'uavsim up mission/scenarios/t12_speed3.yaml' (3 camera-off
drones on lanes 60 m apart, 60 s apart). One call = one commanded speed:

    python3 -m mission.tools.t12_speed_test --speed 14 [--accel 2.5]

Each drone: lift, climb to 40 m, then one path flown OUT and BACK at the commanded speed: a straight
200 m, a 90-degree arc (radius speed^2 / lateral accel, the corner rule of mission.yaml), a straight
150 m, a stop from full speed, a 4 s hold; then back along the same path. Then a 5 m/s climb to 60 m,
down, over the pad, LAND. Tracks are streamed at 1 Hz and flown through the Follower and the speed
governor (its cap = the commanded speed: nothing above it is ever commanded). The path's own
acceleration is --accel; the governor's acceleration cap is set to the same.

It only FLIES. Numbers come after the run from the kit's 10 Hz pose log: analysis.t12_speed_score.
Writes runs/T12_speed_<UTC>/{speed_test.json (phases with times), telemetry.csv}.
"""
import argparse
import copy
import json
import math
import os
import sys
import threading
import time
from datetime import datetime, timezone
from types import SimpleNamespace

import numpy as np

from mission.fleet import Fleet, load_manifest
from mission.mission_plan import start_stop_distance, start_stop_time
from mission.settings import load_config, repo_path
from mission.tools.t10_track_test import DT, K, Recorder, fly, log

H, CLIMB_TOP, CLIMB = 40.0, 60.0, 5.0


def path_points(lane_y, x0, speed, lateral, straight=200.0):
    """The horizontal path (dense, 0.5 m) from (x0, lane_y): straight, 90 degree arc, straight. And
    the length of each piece (straight, arc, straight)."""
    r = speed ** 2 / lateral
    pts = [(x0 + d, lane_y) for d in np.arange(0.0, straight, 0.5)]
    cx, cy = x0 + straight, lane_y + r
    n = int(math.ceil(r * math.pi / 2 / 0.5))
    pts += [(cx + r * math.sin(th), cy - r * math.cos(th)) for th in np.linspace(0, math.pi / 2, n)]
    ex, ey = pts[-1]
    pts += [(ex, ey + d) for d in np.arange(0.5, 150.0, 0.5)]
    P = np.array(pts)
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
    return P, s, (straight, straight + r * math.pi / 2, float(s[-1]))


def build(pad, lane_y, speed, accel, lateral, T, straight=200.0):
    """Times, track points, phase labels and landing index, as t10_track_test.fly expects them."""
    px, py, pz = pad
    P0, S, (s1, s2, sT) = path_points(lane_y, px + 5.0, speed, lateral, straight)
    segs = []

    def vert(x, y, h0, h1, rate, phase):
        d = abs(h1 - h0)
        sgn = 1.0 if h1 >= h0 else -1.0
        segs.append((start_stop_time(d, rate, 2.5, 2.5),
                     lambda tau: (x, y, h0 + sgn * start_stop_distance(tau, d, rate, 2.5, 2.5)), phase))

    def along(rev, v, label):
        dur = start_stop_time(sT, v, accel, accel)

        def f(tau):
            s = start_stop_distance(tau, sT, v, accel, accel)
            q = sT - s if rev else s
            i = min(len(S) - 2, int(np.searchsorted(S, q, "right")) - 1)
            f_ = (q - S[i]) / max(1e-9, S[i + 1] - S[i])
            x, y = P0[i] + (P0[i + 1] - P0[i]) * f_
            return x, y, H
        segs.append((dur, f, label))

    def hold(x, y, h, dur, phase):
        segs.append((dur, lambda tau: (x, y, h), phase))

    def straight(p, q, h, v, phase):
        d = math.dist(p, q)
        dur = start_stop_time(d, v, 2.5, 2.5)
        segs.append((dur, lambda tau: (*[p[i] + (q[i] - p[i]) * start_stop_distance(tau, d, v, 2.5, 2.5) / d for i in (0, 1)], h), phase))

    ex, ey = P0[-1]
    vert(px, py, 0.0, 2.0, 2.0, "lift-off")
    vert(px, py, 2.0, H, 3.0, "up")
    # from over the pad to the path's start: a straight along y at 8 m/s
    sx, sy = P0[0]
    straight((px, py), (sx, sy), H, 8.0, "to-start")
    hold(sx, sy, H, 3.0, "pre-hold")
    along(False, speed, "out")
    hold(ex, ey, H, 4.0, "end-hold")
    along(True, speed, "back")
    hold(sx, sy, H, 3.0, "pre-hold")
    vert(sx, sy, H, CLIMB_TOP, CLIMB, "climb")
    vert(sx, sy, CLIMB_TOP, H, CLIMB, "sink")
    straight((sx, sy), (px, py), H, 8.0, "to-pad")
    hold(px, py, H, 2.0, "hold")
    vert(px, py, H, 3.0, 5.0, "descent")
    total = sum(s[0] for s in segs)
    m = int(math.ceil((T + total) / DT)) + 2 * K
    ts = np.arange(m) * DT
    P, ph, land_i = np.zeros((m, 3)), [], None
    for i, t in enumerate(ts):
        tau = t - T
        if tau < 0:
            P[i], name = (px, py, pz), "pad"
        else:
            for dur, f, name in segs:
                if tau <= dur:
                    x, y, h = f(tau)
                    P[i] = (x, y, pz + h)
                    break
                tau -= dur
            else:
                P[i], name = (px, py, pz + 3.0), "LAND"
                land_i = i if land_i is None else land_i
        ph.append(name)
    return ts, P, ph, land_i


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=float, required=True)
    ap.add_argument("--accel", type=float, default=2.5)
    a = ap.parse_args()
    cfg = copy.deepcopy(load_config())
    cfg["mission"]["speed_ceiling_mps"] = a.speed        # the governor's caps = the commanded speed (this test only)
    cfg["speed_limit_mps"] = a.speed
    cfg["accel_mps2"] = a.accel
    lateral = float(cfg["mission"]["lateral_accel_mps2"])
    fleet = Fleet(load_manifest(cfg["manifest"]), cfg)
    r = fleet.connect_all()
    log(r.reason)
    if not r:
        return 1
    fleet.sync_clocks()
    names = list(fleet.names)
    plans = {}
    for k, nm in enumerate(names):
        pad = tuple(float(c) for c in fleet.drone(nm).info.spawn_enu[:3])
        lane = (k - (len(names) - 1) / 2.0) * 60.0
        plans[nm] = build(pad, lane, a.speed, a.accel, lateral, 20.0 + 60.0 * k, 200.0 + 60.0 * (len(names) - 1 - k))
    m = max(len(p[0]) for p in plans.values())
    A = np.stack([np.vstack([p[1], np.repeat(p[1][-1:], m - len(p[1]), axis=0)]) for p in plans.values()], axis=1)
    pz = np.array([fleet.drone(nm).info.spawn_enu[2] for nm in names])
    air = A[:, :, 2] > pz[None, :] + 0.5
    air &= ~np.stack([np.array([x == "LAND" for x in p[2]] + [True] * (m - len(p[2]))) for p in plans.values()], axis=1)
    dmin = min(float(np.where(air[:, i] & air[:, j], np.linalg.norm(A[:, i] - A[:, j], axis=1), np.inf).min())
               for i in range(len(names)) for j in range(i + 1, len(names)))
    vmax = max(float(np.linalg.norm(np.diff(p[1], axis=0), axis=1).max()) / DT for p in plans.values())
    log(f"speed {a.speed} accel {a.accel}: closest planned pair {dmin:.1f} m, top track speed {vmax:.2f}")
    if dmin < 24.0 or vmax > a.speed + 0.2:
        log("the tool's own tracks fail its check: nothing flies")
        return 2
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_dir = repo_path(os.path.join("runs", f"T12_speed_{stamp}"))
    os.makedirs(run_dir, exist_ok=True)
    rec = Recorder(os.path.join(run_dir, "telemetry.csv"))
    out = {"speed_mps": a.speed, "accel_mps2": a.accel, "lateral_accel_mps2": lateral, "planned_min_pair_m": round(dmin, 1),
           "drones": {}, "per_drone": {}}
    t0 = fleet.sim_time() + 5.0
    out["t0_sim"] = t0
    ns = SimpleNamespace(takeoff_lead=None, early_drone=-1, arm_early=0.0, loss=0, takeoff_alt=2.0, wall_per_sim=1.0)
    for nm in names:                                   # phase time table for the scorer (track time from t0)
        ts, P, ph, li = plans[nm]
        out["drones"][nm] = [(float(ts[i]), ph[i], *[round(float(c), 2) for c in P[i]]) for i in range(len(ts))]
    ths = [threading.Thread(target=fly, args=(fleet.drone(nm), k, cfg, plans[nm], t0, rec, out["per_drone"], ns), daemon=True)
           for k, nm in enumerate(names)]
    for th in ths:
        th.start()
    for th in ths:
        th.join()
    rec.close()
    json.dump(out, open(os.path.join(run_dir, "speed_test.json"), "w"), indent=1)
    log(f"wrote {run_dir}/speed_test.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
