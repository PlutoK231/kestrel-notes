#!/usr/bin/env python3
"""
t11_cam_test.py - T11 part A item 1: how high can a surveyor fly and still find every marker?
ONE drone with the camera under test. Runs INSIDE the simulator container after
'uavsim up mission/scenarios/t11_cam_<tag>.yaml --seed N' (tools/t11/cam_test.sh does all of it).

Two steps, both blind (fair play: only this drone's own camera and telemetry are used in flight;
the organisers' ground truth is read afterwards, by analysis/t11_cam_score.py, to score):

  survey   one lawnmower over the whole search area at --alt with lanes --spacing apart: where
           are the markers? Writes markers.json: for every id our detector confirmed, the mean of
           its estimated positions.
  passes   for every altitude in --alts and every marker in markers.json: --passes straight
           north-south passes at cruise speed, camera straight down, each at its own distance
           east or west of the marker (the list OFFSETS below: from the lane centre out to the
           edge of the footprint where the whole plate is still just in view, both sides, both
           directions). Every pass and every sighting of our detector is logged.

The detector is the mission's (mission/detect.py CameraDetector: 3 frames within 1 s confirm an
id). Its two pixel-sized settings (the adaptive threshold windows, tuned for the shipped
640-pixel image) are scaled with the image width (--thresh-scale auto), nothing else changes.

    python3 -m mission.tools.t11_cam_test survey --alt 40 --spacing 100 --res 3840x2160
    python3 -m mission.tools.t11_cam_test passes --alts 30,35 --markers runs/.../markers.json --res 3840x2160

Writes runs/T11_cam_<step>_<tag>_<UTC>/: passes.csv, sightings.csv, telemetry.csv (5 Hz),
run.json (real-time factor, detector time per frame, image size), markers.json (survey).
Battery time is NOT kept in this test (a camera measurement: one drone flies for hours); every
commanded speed is the mission's cruise (<= 10 m/s).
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

from mission.detect import CameraDetector
from mission.fleet import Fleet, load_manifest
from mission.settings import load_config, repo_path

HEADING = 0.0            # face north: the image's wide side is across the lane (SPEC 4.1)
# where each pass flies, as a share of the usable half-width (footprint half-width minus the
# whole-plate margin): centre twice, then out to the edge; the sign alternates east / west
OFFSETS = (0.0, 0.0, 0.3, 0.5, 0.7, 0.8, 0.9, 0.95, 1.0, 1.0)


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


class CsvLog:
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


def footprint(alt, hfov, w, h):
    """(across, along) metres of ground seen from alt with the camera straight down."""
    tx = math.tan(hfov / 2.0)
    return 2.0 * alt * tx, 2.0 * alt * tx * h / w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("step", choices=("survey", "passes", "both"))
    ap.add_argument("--res", required=True, help="the camera's image size, e.g. 3840x2160")
    ap.add_argument("--tag", default="")
    ap.add_argument("--alt", type=float, default=40.0, help="survey: altitude")
    ap.add_argument("--wait-until", type=float, default=None,
                    help="stay on the pad until this sim time (default: mission.last_marker_s + 10: the kit's "
                         "markers appear one by one, the last at that time; 0 = do not wait)")
    ap.add_argument("--spacing", type=float, default=100.0, help="survey: lane spacing, m")
    ap.add_argument("--alts", default="30", help="passes: altitudes, comma separated")
    ap.add_argument("--markers", help="passes: markers.json of a survey")
    ap.add_argument("--passes", type=int, default=10)
    ap.add_argument("--ids", default="", help="passes: only these marker ids (comma separated)")
    ap.add_argument("--runup", type=float, default=30.0, help="passes: metres before and after the footprint")
    ap.add_argument("--inside", type=float, default=5.0, help="keep this far inside the search area's edge")
    ap.add_argument("--thresh-scale", default="auto", help="scale of the detector's threshold windows (auto = width / 640)")
    ap.add_argument("--transit-alt", type=float, default=None, help="take-off / home altitude (default: the first test altitude)")
    a = ap.parse_args()
    W, H = (int(x) for x in a.res.lower().split("x"))
    cfg = load_config()
    dcfg = dict(cfg["detect"])
    k = W / 640.0 if a.thresh_scale == "auto" else float(a.thresh_scale)
    for key in ("thresh_win_min", "thresh_win_max", "thresh_win_step"):
        dcfg[key] = int(round(dcfg[key] * k)) | (1 if key != "thresh_win_step" else 0)      # (windows must be odd)
    dcfg["thresh_ref_width_px"] = W       # (already scaled just above: detect.py must not scale them again)
    hfov = float(cfg["camera_hfov_rad"])
    margin = float(cfg["scoring"]["whole_plate_margin_m"])
    manifest = load_manifest(cfg["manifest"])
    x0, x1, y0, y1 = (float(v) for v in manifest["roi"]["mission_extent_enu"])
    xa, xb, ya, yb = x0 + a.inside, x1 - a.inside, y0 + a.inside, y1 - a.inside
    alts = [a.alt] if a.step == "survey" else [float(v) for v in a.alts.split(",")]       # (the test altitudes)
    wait_until = float(cfg["mission"]["last_marker_s"]) + 10.0 if a.wait_until is None else a.wait_until
    tag = a.tag or a.res
    run_dir = os.path.join(repo_path("runs"), f"T11_cam_{a.step}_{tag}_" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ"))
    os.makedirs(run_dir)
    json.dump(manifest, open(os.path.join(run_dir, "manifest.json"), "w"))
    fleet = Fleet(manifest, cfg)
    r = fleet.connect_all()
    log(r.reason)
    if not r:
        return 1
    d = fleet.drone(fleet.names[0])
    log(f"drone {d.name} ({manifest['vehicles'][0]['type']}), image {W}x{H}, threshold windows "
        f"{dcfg['thresh_win_min']}..{dcfg['thresh_win_max']} step {dcfg['thresh_win_step']}")

    state = {"pass": None, "ref": None, "img": None}
    passes = CsvLog(os.path.join(run_dir, "passes.csv"),
                    ["pass", "alt_m", "marker_id", "aim_x", "aim_y", "offset_m", "share", "lane_x", "dir",
                     "t_start", "t_end", "y_from", "y_to"])
    sightings = CsvLog(os.path.join(run_dir, "sightings.csv"),
                       ["pass", "alt_m", "marker_id", "start_t", "end_t", "n_frames", "confirmed", "confirm_t",
                        "est_x", "est_y", "max_pose_gap_s"])
    found = {}                                             # id -> [(x, y)] of confirmed sightings

    def on_confirmed(s, img, u, v):
        state["img"] = list(img.shape[:2])
        s.pass_no = state["pass"]

    def on_closed(s):
        n = len(s.frames)
        ex, ey = sum(f[1] for f in s.frames) / n, sum(f[2] for f in s.frames) / n
        ok = s.confirmed_at is not None
        if ok:
            found.setdefault(s.marker_id, []).append((ex, ey))
        sightings.row(**{"pass": getattr(s, "pass_no", state["pass"]), "alt_m": state.get("alt"), "marker_id": s.marker_id,
                         "start_t": f"{s.frames[0][0]:.3f}", "end_t": f"{s.last_t:.3f}", "n_frames": n,
                         "confirmed": int(ok), "confirm_t": f"{s.confirmed_at:.3f}" if ok else "",
                         "est_x": f"{ex:.3f}", "est_y": f"{ey:.3f}",
                         "max_pose_gap_s": f"{max(f[3][2] for f in s.frames):.3f}"})

    import rclpy
    rclpy.init()
    node = rclpy.create_node("t11_cam_test")
    detector = CameraDetector(node, d, dcfg, hfov, manifest["targets"]["marker"]["ids"], on_confirmed, on_closed, None)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()

    telemetry = CsvLog(os.path.join(run_dir, "telemetry.csv"),
                       ["sim_time_s", "wall_time_s", "x", "y", "z", "vx", "vy", "vz", "heading_deg", "pass"])
    stop_log = threading.Event()

    def log_telemetry():
        next_t = None
        while not stop_log.is_set():
            now = d.sim_time()
            if now is not None and (next_t is None or now >= next_t):
                t = d.telemetry()
                telemetry.row(**{"sim_time_s": f"{now:.3f}", "wall_time_s": f"{time.time():.3f}", "x": f"{t.x:.3f}",
                                 "y": f"{t.y:.3f}", "z": f"{t.z:.3f}", "vx": f"{t.vx:.3f}", "vy": f"{t.vy:.3f}",
                                 "vz": f"{t.vz:.3f}", "heading_deg": f"{t.heading_deg:.1f}", "pass": state["pass"] or ""})
                next_t = (math.floor(now / 0.2) + 1) * 0.2
            time.sleep(0.02)
    logger = threading.Thread(target=log_telemetry, daemon=True)
    logger.start()

    def must(r):
        if not r:
            raise RuntimeError(r.reason)

    wall0, sim0 = time.time(), d.sim_time()
    ok, failure, n_pass = True, None, 0
    blocks = []
    try:
        if d.sim_time() < wait_until:
            log(f"on the pad until sim {wait_until:.0f} s (every marker has appeared by then); now {d.sim_time():.0f} s")
            while d.sim_time() < wait_until:
                time.sleep(1.0)
        z0 = a.transit_alt or (a.alt if a.step == "both" else alts[0])
        for step in (d.set_guided, d.arm, lambda: d.takeoff(z0), d.point_camera_down):
            r = step()
            log(r.reason)
            must(r)
        # out through the corridor: straight east from the pad to just inside the search area
        # (the two-sortie geofence is the forest plus a strip to the GCS; in the 1 km world's
        # rectangle this leg is simply the way to the forest)
        sx, sy, _ = d.info.spawn_enu
        must(d.fly_to(xa, sy, z0, HEADING))
        detector.active = True
        marks = None
        if a.step in ("survey", "both"):
            alt = a.alt
            state["alt"] = alt
            n = max(1, math.ceil((xb - xa) / a.spacing))
            xs = [xa + (xb - xa) * (i + 0.5) / n for i in range(n)]
            log(f"survey at {alt:g} m: {n} lanes {(xb - xa) / n:.1f} m apart, footprint {footprint(alt, hfov, W, H)[0]:.0f} m across")
            must(d.fly_to(xs[0], ya, alt, HEADING))
            for i, x in enumerate(xs):
                n_pass += 1
                state["pass"] = n_pass
                yf, yt = (ya, yb) if i % 2 == 0 else (yb, ya)
                must(d.fly_to(x, yf, alt, HEADING))
                t_s = d.sim_time()
                must(d.fly_to(x, yt, alt, HEADING))
                passes.row(**{"pass": n_pass, "alt_m": alt, "marker_id": "", "aim_x": "", "aim_y": "", "offset_m": "",
                              "share": "", "lane_x": f"{x:.2f}", "dir": 1 if yt > yf else -1, "t_start": f"{t_s:.2f}",
                              "t_end": f"{d.sim_time():.2f}", "y_from": f"{yf:.2f}", "y_to": f"{yt:.2f}"})
                log(f"lane {i + 1}/{n} done at sim {d.sim_time():.0f} s; ids so far {sorted(found)}")
            detector.finish()                              # (close the open sightings: they belong to the survey)
            detector.active = True
            marks = {str(k): [sum(p[0] for p in v) / len(v), sum(p[1] for p in v) / len(v)] for k, v in sorted(found.items())}
            json.dump({"markers": {k: [round(c, 2) for c in v] for k, v in marks.items()},
                       "sightings": {str(k): len(v) for k, v in found.items()}, "alt_m": alt},
                      open(os.path.join(run_dir, "markers.json"), "w"), indent=1)
            log(f"survey found {len(marks)} of {len(manifest['targets']['marker']['ids'])} ids")
        if a.step in ("passes", "both"):
            if marks is None:
                marks = json.load(open(a.markers))["markers"]
            ids = [int(v) for v in a.ids.split(",")] if a.ids else sorted(int(k) for k in marks)
            for alt in alts:
                state["alt"] = alt
                state["pass"] = None
                across, along = footprint(alt, hfov, W, H)
                use = across / 2.0 - margin                # the whole plate is in view out to here
                half = along / 2.0 + margin + a.runup
                must(d.change_altitude(alt, HEADING))
                t_block = d.sim_time()
                # nearest marker next (a simple tour)
                todo, pos = list(ids), (d.telemetry().x, d.telemetry().y)
                while todo:
                    mid = min(todo, key=lambda m: math.dist(pos, marks[str(m)]))
                    todo.remove(mid)
                    mx, my = marks[str(mid)]
                    offs = []
                    for j in range(a.passes):
                        share = OFFSETS[j % len(OFFSETS)]
                        sign = 1.0 if j % 2 == 0 else -1.0
                        if not (xa <= mx + sign * share * use <= xb):      # (that side is outside the area: the other side)
                            sign = -sign
                        offs.append((sign * share * use, share))
                    offs.sort()
                    for j, (off, share) in enumerate(offs):
                        n_pass += 1
                        direction = 1 if j % 2 == 0 else -1
                        x = min(xb, max(xa, mx + off))
                        yf = min(yb, max(ya, my - direction * half))
                        yt = min(yb, max(ya, my + direction * half))
                        state["pass"] = None
                        must(d.fly_to(x, yf, alt, HEADING))
                        state["pass"] = n_pass
                        t_s = d.sim_time()
                        must(d.fly_to(x, yt, alt, HEADING))
                        passes.row(**{"pass": n_pass, "alt_m": alt, "marker_id": mid, "aim_x": f"{mx:.2f}", "aim_y": f"{my:.2f}",
                                      "offset_m": f"{x - mx:.2f}", "share": share, "lane_x": f"{x:.2f}", "dir": direction,
                                      "t_start": f"{t_s:.2f}", "t_end": f"{d.sim_time():.2f}", "y_from": f"{yf:.2f}", "y_to": f"{yt:.2f}"})
                    pos = (mx, my)
                    log(f"alt {alt:g} m: marker {mid} done ({a.passes} passes) at sim {d.sim_time():.0f} s")
                blocks.append({"alt_m": alt, "sim_s": round(d.sim_time() - t_block, 1), "across_m": round(across, 1),
                               "along_m": round(along, 1), "usable_half_width_m": round(use, 1)})
        state["pass"] = None
        detector.finish()
    except Exception as exc:
        ok, failure = False, repr(exc)
        log(f"FAILED: {failure}")
        detector.finish()

    if d.telemetry().armed:
        sx, sy, _ = d.info.spawn_enu
        for step in (lambda: d.fly_to(xa, d.telemetry().y, d.telemetry().z, HEADING),      # west edge, then along it
                     lambda: d.fly_to(xa, sy, d.telemetry().z, HEADING), d.land_at_spawn):  # to the corridor, home
            r = step()
            log(r.reason)
    stop_log.set()
    logger.join()
    wall, sim = time.time() - wall0, d.sim_time() - sim0
    st = detector.stats
    result = {"ok": ok, "failure": failure, "step": a.step, "camera": manifest["vehicles"][0]["type"], "image": [W, H],
              "image_seen": state["img"], "alts_m": alts, "passes": n_pass, "wall_s": round(wall, 1), "sim_s": round(sim, 1),
              "rtf": round(sim / wall, 3), "detector_stats": st,
              "detect_ms_per_frame": round(1000.0 * st["proc_wall_s"] / max(1, st["frames"]), 1),
              "frames_per_sim_s": round(st["frames"] / max(1e-9, sim), 2), "thresh_windows": [dcfg["thresh_win_min"], dcfg["thresh_win_max"], dcfg["thresh_win_step"]],
              "blocks": blocks, "offsets_share": list(OFFSETS)}
    json.dump(result, open(os.path.join(run_dir, "run.json"), "w"), indent=1)
    log(f"done: {json.dumps({k: result[k] for k in ('ok', 'failure', 'passes', 'rtf', 'detect_ms_per_frame')})}")
    for c in (passes, sightings, telemetry):
        c.close()
    rclpy.shutdown()
    spin.join(timeout=5)
    fleet.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
