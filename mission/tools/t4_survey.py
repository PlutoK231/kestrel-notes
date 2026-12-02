#!/usr/bin/env python3
"""
t4_survey.py - the T4 demo: ONE drone surveys the whole forest, finds the
markers and reports them to the GCS. Runs INSIDE the simulator container after
'uavsim up mission/scenarios/t4_survey.yaml --seed N'.

    cd /workspace && source /opt/ros/humble/setup.bash
    python3 -m mission.tools.t4_survey --alt 20        # run A (and --alt 25 for run B)

Steps:
  1. Plan the lanes for this altitude (mission/planner.py) from the manifest's
     search area, test/params.yaml and mission.yaml.
  2. Take off to 45 m, camera down, fly to the start of lane 0, descend.
  3. Sweep lawnmower style (mission/sweep.py) until sim time >= 1850 s. Five
     times per sim second: target = route position, with the route velocity as
     feed-forward, heading north.
  4. Camera frames -> markers -> confirmed sightings (mission/detect.py). A new
     id is reported straight to the GCS (mission/agents/gcs.py; no radio yet).
  5. Climb to 70 m, fly home, land on the drone's own pad.

Writes runs/T4_<alt>m_<UTC time>/: telemetry.csv (5 Hz), detections.csv (each
confirmed sighting), sightings.csv (each sighting when it ends), reports.csv,
images/ (report images), frames/ (every camera frame, kept local), run.json.
"""

import argparse
import csv
import json
import math
import os
import shutil
import sys
import threading
import time
from datetime import datetime, timezone

from mission.agents.gcs import GCS, Report
from mission.detect import CameraDetector, make_report_images
from mission.fleet import Fleet, load_manifest
from mission.planner import pass_time, plan_lanes
from mission.settings import load_config, load_params, repo_path
from mission.sweep import Route, lawnmower

HEADING = 0.0   # face north: the camera's wide side is across the lane (SPEC 4.1)


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


class CsvLog:
    """A CSV file that is flushed after every row (so a crash loses nothing)."""

    def __init__(self, path, fields):
        self.lock = threading.Lock()
        self.file = open(path, "w", newline="")
        self.out = csv.DictWriter(self.file, fieldnames=fields)
        self.out.writeheader()

    def row(self, **values):
        with self.lock:
            self.out.writerow(values)
            self.file.flush()

    def close(self):
        self.file.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--alt", type=float, help="survey altitude in metres (default: survey_alt_m)")
    ap.add_argument("--until", type=float, help="sweep until this sim time (default: sweep_until_s; "
                                                "a smaller value is for short test flights only)")
    args = ap.parse_args()

    cfg = load_config()
    tcfg, dcfg, pcfg = cfg["t4_survey"], cfg["detect"], cfg["planner"]
    if args.until:
        tcfg["sweep_until_s"] = args.until
    params = load_params(cfg["params_file"])
    alt = args.alt or cfg["survey_alt_m"]
    manifest = load_manifest(cfg["manifest"])

    # ---- 1. plan --------------------------------------------------------------
    plan = plan_lanes(manifest["roi"]["mission_extent_enu"], alt, cfg["camera_hfov_rad"],
                      pcfg["image_w_px"], pcfg["image_h_px"], pcfg["edge_see_m"],
                      pcfg["strip_overlap_m"], pcfg["hop_margin"], params["R_COMM"],
                      params["R_SAFE"], pcfg["safety_extra_m"])
    v, a = cfg["speed_mps"], cfg["accel_mps2"]
    log(f"plan at {alt:g} m: {len(plan.xs)} lanes, spacing {plan.spacing:.1f} m, footprint "
        f"{plan.width:.1f} x {plan.length:.1f} m, y_turn {plan.y_turn:.1f} m, "
        f"pass {pass_time(plan.y_turn, v, a):.1f} s")

    run_dir = os.path.join(repo_path(tcfg["runs_dir"]),
                           f"T4_{alt:g}m_" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ"))
    frames_dir = os.path.join(run_dir, "frames")
    os.makedirs(frames_dir)
    shutil.copy(cfg["manifest"], os.path.join(run_dir, "manifest.json"))

    fleet = Fleet(manifest, cfg)
    r = fleet.connect_all()
    log(r.reason)
    if not r:
        return 1
    if len(fleet.names) != 1:
        log(f"note: {len(fleet.names)} drones in the manifest; only the first one flies")
    d = fleet.drone(fleet.names[0])

    # ---- logs and GCS -----------------------------------------------------------
    gcs = GCS(run_dir, fleet.sim_time)
    detections = CsvLog(os.path.join(run_dir, "detections.csv"),
                        ["sighting", "marker_id", "first_frame_t", "confirm_t", "est_x", "est_y",
                         "n_frames", "max_pose_gap_s", "height_m", "clock_offset_s", "reported"])
    sightings = CsvLog(os.path.join(run_dir, "sightings.csv"),
                       ["sighting", "marker_id", "start_t", "end_t", "n_frames", "confirmed",
                        "est_x", "est_y", "max_pose_gap_s"])
    state = {"ref": None, "seg": None, "cruise": False}     # the control loop's current target
    counter = {"n": 0}

    def on_confirmed(s, img, u, v):
        frames = detector.confirmer.confirming_frames(s)
        ex = sum(f[1] for f in frames) / len(frames)
        ey = sum(f[2] for f in frames) / len(frames)
        counter["n"] += 1
        s.number = counter["n"]
        new = s.marker_id not in gcs.reported_ids()
        if new:     # report only ids the GCS doesn't have yet (SPEC 7)
            crop, small = make_report_images(img, u, v, dcfg["crop_px"], dcfg["report_frame_px"],
                                             dcfg["jpeg_quality"])
            gcs.receive(Report(s.marker_id, ex, ey, frames[0][0], d.name, len(frames), crop, small))
        detections.row(sighting=s.number, marker_id=s.marker_id, first_frame_t=f"{frames[0][0]:.3f}",
                       confirm_t=f"{frames[-1][0]:.3f}", est_x=f"{ex:.3f}", est_y=f"{ey:.3f}",
                       n_frames=len(frames), max_pose_gap_s=f"{max(f[3][2] for f in frames):.3f}",
                       height_m=f"{frames[-1][3][3]:.2f}",
                       clock_offset_s=f"{detector.clock_offset:.3f}", reported=int(new))
        log(f"marker {s.marker_id} confirmed at ({ex:.1f}, {ey:.1f}){' -> reported' if new else ''}")

    def on_closed(s):
        n = len(s.frames)
        sightings.row(sighting=getattr(s, "number", ""), marker_id=s.marker_id,
                      start_t=f"{s.frames[0][0]:.3f}", end_t=f"{s.last_t:.3f}", n_frames=n,
                      confirmed=int(s.confirmed_at is not None),
                      est_x=f"{sum(f[1] for f in s.frames) / n:.3f}",
                      est_y=f"{sum(f[2] for f in s.frames) / n:.3f}",
                      max_pose_gap_s=f"{max(f[3][2] for f in s.frames):.3f}")

    import rclpy
    rclpy.init()
    node = rclpy.create_node("t4_survey")
    detector = CameraDetector(node, d, dcfg, cfg["camera_hfov_rad"], manifest["targets"]["marker"]["ids"],
                              on_confirmed, on_closed, frames_dir)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()

    # Telemetry at 5 Hz of sim time, with the current target so the flight can be checked.
    telemetry = CsvLog(os.path.join(run_dir, "telemetry.csv"),
                       ["sim_time_s", "wall_time_s", "x", "y", "z", "vx", "vy", "vz", "heading_deg",
                        "armed", "mode", "gps_time_s", "ref_x", "ref_y", "ref_vx", "ref_vy",
                        "segment", "kind", "lane", "cruise"])
    stop_log = threading.Event()

    def log_telemetry():
        period, next_t = 1.0 / tcfg["telemetry_log_hz"], None
        while True:
            stopping = stop_log.is_set()
            now = d.sim_time()
            if now is not None and (stopping or next_t is None or now >= next_t):
                t, ref, seg = d.telemetry(), state["ref"], state["seg"]
                telemetry.row(sim_time_s=f"{now:.3f}", wall_time_s=f"{time.time():.3f}",
                              x=f"{t.x:.3f}", y=f"{t.y:.3f}", z=f"{t.z:.3f}", vx=f"{t.vx:.3f}",
                              vy=f"{t.vy:.3f}", vz=f"{t.vz:.3f}", heading_deg=f"{t.heading_deg:.1f}",
                              armed=int(t.armed), mode=t.mode,
                              gps_time_s=f"{t.gps_time_s:.6f}" if t.gps_time_s else "",
                              ref_x=f"{ref[0]:.3f}" if ref else "", ref_y=f"{ref[1]:.3f}" if ref else "",
                              ref_vx=f"{ref[2]:.3f}" if ref else "", ref_vy=f"{ref[3]:.3f}" if ref else "",
                              segment=ref[4] if ref else "", kind=seg.kind if seg else "",
                              lane=seg.lane if seg else "", cruise=int(state["cruise"]))
                next_t = (math.floor(now / period) + 1) * period
            if stopping:
                break
            time.sleep(0.02)
    logger = threading.Thread(target=log_telemetry, daemon=True)
    logger.start()

    wall0, sim0 = time.time(), d.sim_time()
    phases = {}          # phase name -> [start, end] sim time (for the report)
    ok, failure = True, None
    route = None
    try:
        # ---- 2. out to the start of lane 0 ---------------------------------------
        # Horizontal legs on our own route (fly_to); height changes straight up/down.
        x0, y0 = plan.xs[0], -plan.y_turn
        out_alt = cfg["transit_out_alt_m"]
        for name, step in (("guided", d.set_guided), ("arm", d.arm),
                           ("take-off", lambda: d.takeoff(out_alt)), ("camera", d.point_camera_down),
                           ("out leg", lambda: d.fly_to(x0, y0, out_alt, HEADING)),
                           ("descend", lambda: d.change_altitude(alt, HEADING))):
            t_phase = d.sim_time()
            r = step()
            phases[name] = [round(t_phase, 2), round(d.sim_time(), 2)]
            log(r.reason)
            if not r:
                raise RuntimeError(r.reason)

        # ---- 3. sweep until sweep_until_s ------------------------------------------
        t_start = d.sim_time()
        needed = tcfg["sweep_until_s"] - t_start
        passes = max(1, math.ceil(needed / pass_time(plan.y_turn, v, a)) + 2)
        route = Route(lawnmower(plan.xs, plan.y_turn, passes), v, a, d.motion.smoothing_s)
        log(f"sweep starts at sim {t_start:.1f} s; route {len(route.segments)} segments, "
            f"{route.duration:.0f} s; stops at sim {tcfg['sweep_until_s']} s")
        detector.active = True
        tick = 1.0 / d.motion.rate_hz
        next_tick, last_seg = t_start, -1
        while True:
            now = d.sim_time()
            if now >= tcfg["sweep_until_s"]:
                break
            if now >= next_tick:
                x, y, vx, vy, ax, ay, i, cruise = route.ref(now - t_start)
                state["ref"], state["seg"], state["cruise"] = (x, y, vx, vy, i), route.segments[i], cruise
                r = d.send_target(x, y, alt, HEADING, velocity=(vx, vy, 0.0), acceleration=(ax, ay, 0.0))
                if not r:
                    raise RuntimeError(r.reason)
                if i != last_seg:
                    seg = route.segments[i]
                    log(f"segment {i}: {seg.kind} lane {seg.lane} at sim {now:.0f} s; "
                        f"{len(gcs.reported_ids())} markers reported")
                    last_seg = i
                next_tick += tick
                if next_tick < now:           # fell behind (slow wall clock): don't burst
                    next_tick = now + tick
            time.sleep(cfg["fleet"]["poll_wall_s"])
        detector.finish()
        phases["sweep"] = [round(t_start, 2), round(d.sim_time(), 2)]
        log(f"sweep done at sim {d.sim_time():.1f} s")
    except Exception as exc:          # anything at all: log it, then still try to land
        ok, failure = False, repr(exc)
        log(f"FAILED: {failure}")
        detector.finish()

    # ---- 5. home at 70 m and land -------------------------------------------------
    state["ref"], state["seg"], state["cruise"] = None, None, False
    t = d.telemetry()
    sx, sy, _ = d.info.spawn_enu
    if t.armed:
        back_alt = cfg["transit_back_alt_m"]
        # Climb where it is (it brakes from the sweep first), fly home on our route,
        # then land_at_spawn lines up over the pad (route again) and lands straight down.
        for name, step in (("climb", lambda: d.change_altitude(back_alt, HEADING)),
                           ("home leg", lambda: d.fly_to(sx, sy, back_alt, HEADING)),
                           ("land", d.land_at_spawn)):
            t_phase = d.sim_time()
            r = step()
            phases[name] = [round(t_phase, 2), round(d.sim_time(), 2)]
            log(r.reason)
            if not r:
                ok, failure = False, failure or r.reason
                break
    t = d.telemetry()
    landed_dist = math.dist((t.x, t.y), (sx, sy))
    log(f"landed {landed_dist:.3f} m from the spawn point, armed {t.armed}")

    stop_log.set()
    logger.join()
    wall, sim = time.time() - wall0, d.sim_time() - sim0
    result = {"ok": ok, "failure": failure, "altitude_m": alt, "wall_s": round(wall, 1),
              "sim_s": round(sim, 1), "rtf": round(sim / wall, 3), "end_sim_time_s": d.sim_time(),
              "landed_distance_m": round(landed_dist, 3), "armed_at_end": t.armed,
              "plan": {"lanes_x": [round(x, 3) for x in plan.xs], "spacing_m": round(plan.spacing, 3),
                       "footprint_m": [round(plan.width, 3), round(plan.length, 3)],
                       "y_turn_m": round(plan.y_turn, 3)},
              "reported_ids": sorted(gcs.reported_ids()), "report_repeats_ignored": gcs.repeats,
              "phases_sim_s": phases, "speed_mps": v,
              "detector_stats": detector.stats, "camera_clock_offset_s": round(detector.clock_offset, 4),
              "params": params}
    with open(os.path.join(run_dir, "run.json"), "w") as f:
        json.dump(result, f, indent=1)
    log(f"done: {json.dumps(result)}")
    for c in (gcs, detections, sightings, telemetry):
        c.close()
    rclpy.shutdown()
    spin.join(timeout=5)
    fleet.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
