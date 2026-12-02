#!/usr/bin/env python3
"""
t4_score.py - score a finished T4 survey run against the simulator's ground truth.

KEPT OUTSIDE mission/ ON PURPOSE: it reads ground_truth.json, which mission code
must never read (fair-play rules). Run it only AFTER 'uavsim down'.

    python3 -m analysis.t4_score runs/T4_20m_<time> uavsim/uavsim_runs/<team>_<time> [MARGIN_M]

Reads our run folder (telemetry.csv, sightings.csv, detections.csv, reports.csv,
run.json, frames/) and the kit's run log folder (ground_truth.json). Writes
score.json and missed/ (one annotated frame per missed pass) into our run folder.
MARGIN_M (default: scoring.whole_plate_margin_m in mission.yaml, 2.2 m, task T4b) is how far inside every edge of the footprint the
marker centre must be. 2.2 m = half the 3 m plate's diagonal (2.12 m) rounded up,
so the WHOLE plate is in view. With MARGIN_M = 0 you get T4's original definition
(centre in view), written to score.json / missed/; any other margin writes
score_margin<M>.json / missed_margin<M>/ so the original files are kept.

Definitions (task T4):
  * pass: the whole marker plate was inside the camera footprint (marker centre
    at least MARGIN_M inside every edge; footprint from our telemetry, camera
    straight down) for >= 1 s of sim time, while the marker existed (after its
    appear_s). Only during the sweep.
  * detected pass: a CONFIRMED sighting of that marker id overlaps the pass.
  * across-track distance: the marker's distance from the lane line.
  * false report: an id not in the layout, or more than 5 m from the truth.
"""

import csv
import json
import math
import os
import statistics
import sys
from collections import defaultdict

import cv2

from mission.planner import focal_px, footprint
from mission.safety import Geofence, fence_from_config
from mission.settings import load_config

LOG_DT = 0.2            # telemetry rows are 5 Hz of sim time
MIN_PASS_S = 1.0        # a pass needs the marker in view for at least this long
OVERLAP_MARGIN_S = 0.5  # a sighting counts for a pass if it overlaps it within this margin
FALSE_REPORT_M = 5.0
BAND_M = 5.0


def read_csv(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def stats(values):
    if not values:
        return {"n": 0}
    return {"n": len(values), "mean": round(statistics.mean(values), 3),
            "max": round(max(values), 3), "min": round(min(values), 3)}


DEFAULT_MARGIN_M = load_config()["scoring"]["whole_plate_margin_m"]   # 2.2 m, mission.yaml


def in_footprint(row, mx, my, hfov, w_px, h_px, margin=0.0):
    """True if ground point (mx, my) is at least `margin` metres inside every edge
    of the footprint of this telemetry row."""
    h = float(row["z"])
    if h <= 1.0:
        return False
    w, lf = footprint(h, hfov, w_px, h_px)
    dx, dy = mx - float(row["x"]), my - float(row["y"])
    hd = math.radians(float(row["heading_deg"]))
    right = dx * math.cos(hd) - dy * math.sin(hd)       # into the drone's own frame
    forward = dx * math.sin(hd) + dy * math.cos(hd)
    return abs(right) <= w / 2 - margin and abs(forward) <= lf / 2 - margin


def marker_pixel(row, mx, my, hfov, w_px, h_px):
    """Where the true marker should appear in the image (for annotating frames)."""
    h = float(row["z"])
    fx = focal_px(hfov, w_px)
    dx, dy = mx - float(row["x"]), my - float(row["y"])
    hd = math.radians(float(row["heading_deg"]))
    right = dx * math.cos(hd) - dy * math.sin(hd)
    forward = dx * math.sin(hd) + dy * math.cos(hd)
    return int(round(w_px / 2 + right * fx / h)), int(round(h_px / 2 - forward * fx / h))


def main(run_dir, kit_dir, margin=DEFAULT_MARGIN_M):
    suffix = "" if margin == 0 else f"_margin{margin:g}"
    cfg = load_config()
    hfov = cfg["camera_hfov_rad"]
    w_px, h_px = cfg["planner"]["image_w_px"], cfg["planner"]["image_h_px"]
    gt = json.load(open(os.path.join(kit_dir, "ground_truth.json")))
    markers = {r["marker"]["aruco_id"]: {"x": r["marker"]["enu"][0], "y": r["marker"]["enu"][1],
                                         "appear_s": r["appear_s"]} for r in gt["rois"]}
    tele = read_csv(os.path.join(run_dir, "telemetry.csv"))
    sweep = [r for r in tele if r["kind"]]                 # rows while the sweep was running
    sightings = [s for s in read_csv(os.path.join(run_dir, "sightings.csv"))]
    detections = read_csv(os.path.join(run_dir, "detections.csv"))
    reports = read_csv(os.path.join(run_dir, "reports.csv"))
    run = json.load(open(os.path.join(run_dir, "run.json")))
    frames_dir = os.path.join(run_dir, "frames")
    frame_times = sorted(float(f[:-4]) for f in os.listdir(frames_dir)) if os.path.isdir(frames_dir) else []
    missed_dir = os.path.join(run_dir, "missed" + suffix)
    os.makedirs(missed_dir, exist_ok=True)
    out = {"run": run_dir, "kit_run": kit_dir, "altitude_m": run["altitude_m"], "margin_m": margin}

    # ---- passes --------------------------------------------------------------------
    passes = []

    def close(mid, rows):
        """A run of consecutive in-view rows becomes a pass if it lasted >= 1 s."""
        if rows:
            t0, t1 = float(rows[0]["sim_time_s"]), float(rows[-1]["sim_time_s"]) + LOG_DT
            if t1 - t0 >= MIN_PASS_S:
                passes.append({"marker_id": mid, "t0": t0, "t1": t1, "rows": rows})

    for mid, m in markers.items():
        current = []
        for r in sweep:
            t = float(r["sim_time_s"])
            inside = t >= m["appear_s"] and in_footprint(r, m["x"], m["y"], hfov, w_px, h_px, margin)
            if not inside:
                close(mid, current)
                current = []
                continue
            if current and t - float(current[-1]["sim_time_s"]) > 1.5 * LOG_DT:   # a gap in the log
                close(mid, current)
                current = []
            current.append(r)
        close(mid, current)
    passes.sort(key=lambda p: p["t0"])

    for n, p in enumerate(passes, 1):
        m = markers[p["marker_id"]]
        kinds = {r["kind"] for r in p["rows"]}
        p["kind"] = "pass" if kinds == {"pass"} else "+".join(sorted(kinds))
        lane_x = statistics.mean(float(r["ref_x"]) for r in p["rows"])
        p["across_track_m"] = abs(m["x"] - lane_x) if p["kind"] == "pass" else None
        closest = min(p["rows"], key=lambda r: math.dist((float(r["x"]), float(r["y"])), (m["x"], m["y"])))
        p["closest_t"] = float(closest["sim_time_s"])
        p["closest_m"] = math.dist((float(closest["x"]), float(closest["y"])), (m["x"], m["y"]))
        hits = [s for s in sightings if int(s["marker_id"]) == p["marker_id"]
                and float(s["start_t"]) <= p["t1"] + OVERLAP_MARGIN_S
                and float(s["end_t"]) >= p["t0"] - OVERLAP_MARGIN_S]
        p["detected"] = any(s["confirmed"] == "1" for s in hits)
        p["seen_frames"] = sum(int(s["n_frames"]) for s in hits)
        p["number"] = n
        if not p["detected"] and frame_times:              # save the frame nearest the closest moment
            ft = min(frame_times, key=lambda t: abs(t - p["closest_t"]))
            img = cv2.imread(os.path.join(frames_dir, f"{ft:010.3f}.jpg"))
            if img is not None:
                u, v = marker_pixel(closest, m["x"], m["y"], hfov, img.shape[1], img.shape[0])
                cv2.circle(img, (u, v), 22, (0, 0, 255), 2)
                name = f"pass{n:03d}_id{p['marker_id']}_t{ft:.1f}.jpg"
                cv2.imwrite(os.path.join(missed_dir, name), img)
                p["missed_frame"] = name
                p["missed_frame_dt"] = round(ft - p["closest_t"], 3)

    detected = [p for p in passes if p["detected"]]
    out["passes"] = {"total": len(passes), "detected": len(detected),
                     "rate": round(len(detected) / len(passes), 3) if passes else None,
                     "by_kind": {}}
    for kind in sorted({p["kind"] for p in passes}):
        ps = [p for p in passes if p["kind"] == kind]
        out["passes"]["by_kind"][kind] = {"total": len(ps), "detected": sum(p["detected"] for p in ps)}
    bands = defaultdict(lambda: [0, 0])
    for p in passes:
        if p["across_track_m"] is not None:
            b = int(p["across_track_m"] // BAND_M)
            bands[b][0] += 1
            bands[b][1] += p["detected"]
    out["across_track_bands"] = {f"{b * BAND_M:g}-{(b + 1) * BAND_M:g} m":
                                 {"passes": n, "detected": d, "rate": round(d / n, 3)}
                                 for b, (n, d) in sorted(bands.items())}
    out["pass_list"] = [{k: (round(v, 2) if isinstance(v, float) else v) for k, v in p.items() if k != "rows"}
                        for p in passes]

    # ---- markers found, position error, false reports ---------------------------------
    report_err, false_reports = [], []
    for r in reports:
        mid = int(r["marker_id"])
        if mid not in markers:
            false_reports.append({"marker_id": mid, "why": "id not in the layout"})
            continue
        e = math.dist((float(r["x"]), float(r["y"])), (markers[mid]["x"], markers[mid]["y"]))
        report_err.append(e)
        if e > FALSE_REPORT_M:
            false_reports.append({"marker_id": mid, "why": f"{e:.1f} m from the truth"})
    out["markers_found"] = {"reported": sorted(int(r["marker_id"]) for r in reports),
                            "count": len(reports), "of": len(markers)}
    out["position_error_reports_m"] = stats(report_err)
    out["false_reports"] = false_reports

    # Every confirmed sighting: error, and the along-track part split by direction of travel
    # (a clock offset between camera and telemetry would show up as opposite biases).
    det_err, along = [], {"north": [], "south": []}
    for dct in detections:
        mid = int(dct["marker_id"])
        if mid not in markers:
            continue
        ex, ey = float(dct["est_x"]), float(dct["est_y"])
        det_err.append(math.dist((ex, ey), (markers[mid]["x"], markers[mid]["y"])))
        t = float(dct["first_frame_t"])
        row = min(sweep, key=lambda r: abs(float(r["sim_time_s"]) - t))
        vy = float(row["vy"])
        if abs(vy) > 5:
            along["north" if vy > 0 else "south"].append(ey - markers[mid]["y"])
    out["position_error_detections_m"] = stats(det_err)
    out["along_track_error_by_direction_m"] = {k: stats(v) for k, v in along.items()}
    out["position_error_sightings_all_frames_m"] = stats(
        [math.dist((float(s["est_x"]), float(s["est_y"])), (markers[int(s["marker_id"])]["x"],
                                                            markers[int(s["marker_id"])]["y"]))
         for s in sightings if s["confirmed"] == "1" and int(s["marker_id"]) in markers])
    out["pose_gap_s"] = stats([float(d["max_pose_gap_s"]) for d in detections])

    # ---- report images and latency ------------------------------------------------------
    out["report_images_kb"] = {"crop": stats([int(r["crop_bytes"]) / 1000 for r in reports]),
                               "frame_320x240": stats([int(r["frame_bytes"]) / 1000 for r in reports])}
    out["latency_s"] = stats([float(r["latency_s"]) for r in reports])

    # ---- flight ------------------------------------------------------------------------
    cruise = [r for r in sweep if r["kind"] == "pass" and r["cruise"] == "1"]
    speeds = [math.hypot(float(r["vx"]), float(r["vy"])) for r in cruise]
    lane_rows = [r for r in sweep if r["kind"] == "pass"]
    out["flight"] = {
        "cruise_speed_mps": stats(speeds),
        "cruise_rows_within_10_pm_0.5": round(sum(9.5 <= s <= 10.5 for s in speeds) / len(speeds), 4) if speeds else None,
        "max_speed_sweep_mps": round(max(math.hypot(float(r["vx"]), float(r["vy"])) for r in sweep), 3),
        "max_speed_whole_run_mps": round(max(math.hypot(float(r["vx"]), float(r["vy"])) for r in tele), 3),
        "cross_track_m_cruise": stats([abs(float(r["x"]) - float(r["ref_x"])) for r in cruise]),
        "cross_track_m_all_lane_rows": stats([abs(float(r["x"]) - float(r["ref_x"])) for r in lane_rows]),
        "along_track_lag_m_cruise": stats([abs(float(r["y"]) - float(r["ref_y"])) for r in cruise]),
        "altitude_m_sweep": stats([float(r["z"]) for r in sweep]),
    }
    fence = fence_from_config(cfg)
    out["geofence_exit_rows"] = sum(not fence.contains(float(r["x"]), float(r["y"]), float(r["z"])) for r in tele)
    out["times"] = {"wall_s": run["wall_s"], "sim_s": run["sim_s"], "rtf": run["rtf"],
                    "sweep_start_s": float(sweep[0]["sim_time_s"]) if sweep else None,
                    "sweep_end_s": float(sweep[-1]["sim_time_s"]) if sweep else None}
    out["landing"] = {"distance_m": run["landed_distance_m"], "armed_at_end": run["armed_at_end"],
                      "ok": run["ok"], "failure": run["failure"]}

    with open(os.path.join(run_dir, f"score{suffix}.json"), "w") as f:
        json.dump(out, f, indent=1)
    brief = {k: v for k, v in out.items() if k != "pass_list"}
    print(json.dumps(brief, indent=1))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else DEFAULT_MARGIN_M)
