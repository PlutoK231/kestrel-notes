#!/usr/bin/env python3
"""
t11_cam_score.py - T11 part A item 1: score camera test flights AFTER the run.

KEPT OUTSIDE mission/ ON PURPOSE: it reads the kit's ground_truth.json, which mission code may
never read (fair play). Input: one or more run folders of mission/tools/t11_cam_test.py (step
"passes"), each with kit_run.txt (its kit run log folder, relative to the repo).

    python -m analysis.t11_cam_score runs/T11_cam_passes_... [more runs] [--out FILE.json]

For every pass over a marker:
  opportunity  the WHOLE plate was inside the camera's footprint (the marker centre at least
               scoring.whole_plate_margin_m inside every edge, from the drone's own 5 Hz
               telemetry and its real height) for at least 1 s, after the marker appeared;
  found        our detector confirmed that id during the pass (3 frames within 1 s);
  offset       how far the marker really was from the drone's lane (closest approach).
Per altitude: opportunities, found, rate; frames per found marker; position error; found /
opportunities by distance from the lane centre; and the distance out to which EVERY
opportunity was found.
"""
import argparse
import csv
import json
import math
import os
import sys
from collections import defaultdict

from mission.settings import load_config, repo_path


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def score_run(run_dir, cfg):
    hfov = float(cfg["camera_hfov_rad"])
    margin = float(cfg["scoring"]["whole_plate_margin_m"])
    run = json.load(open(os.path.join(run_dir, "run.json")))
    W, H = run["image"]
    kit = repo_path(open(os.path.join(run_dir, "kit_run.txt")).read().strip())
    gt = json.load(open(os.path.join(kit, "ground_truth.json")))
    truth = {r["marker"]["aruco_id"]: (r["marker"]["enu"][0], r["marker"]["enu"][1], r["appear_s"]) for r in gt["rois"]}
    tele = [(float(r["sim_time_s"]), float(r["x"]), float(r["y"]), float(r["z"]), float(r["vx"]), float(r["vy"]))
            for r in read_csv(os.path.join(run_dir, "telemetry.csv"))]
    sight = read_csv(os.path.join(run_dir, "sightings.csv"))
    tx = math.tan(hfov / 2.0)
    rows = []
    for p in read_csv(os.path.join(run_dir, "passes.csv")):
        if p["marker_id"] == "":
            continue
        mid, t0, t1 = int(p["marker_id"]), float(p["t_start"]), float(p["t_end"])
        mx, my, appear = truth[mid]
        seg = [r for r in tele if t0 <= r[0] <= t1]
        if not seg:
            continue
        inside = [r for r in seg if abs(mx - r[1]) <= r[3] * tx - margin and abs(my - r[2]) <= r[3] * tx * H / W - margin]
        in_view = (inside[-1][0] - inside[0][0] + 0.2) if inside else 0.0
        near = min(seg, key=lambda r: abs(r[2] - my))
        mine = [s for s in sight if int(s["marker_id"]) == mid and float(s["end_t"]) >= t0 - 0.5 and float(s["start_t"]) <= t1 + 0.5]
        conf = [s for s in mine if s["confirmed"] == "1"]
        est = [(float(s["est_x"]), float(s["est_y"])) for s in conf]
        rows.append({"run": os.path.basename(run_dir), "camera": run["camera"], "image": f"{W}x{H}", "alt_m": float(p["alt_m"]),
                     "marker_id": mid, "pass": int(p["pass"]), "offset_m": round(near[1] - mx, 2), "height_m": round(near[3], 2),
                     "speed_mps": round(math.hypot(near[4], near[5]), 2), "in_view_s": round(in_view, 2),
                     "opportunity": in_view >= 1.0 and t0 >= appear, "found": bool(conf),
                     "frames": sum(int(s["n_frames"]) for s in mine),
                     "pos_err_m": round(min(math.dist(e, (mx, my)) for e in est), 2) if est else None,
                     "half_width_m": round(near[3] * tx, 1)})
    return rows, run


def summarise(rows):
    out = {}
    for alt in sorted({r["alt_m"] for r in rows}):
        rs = [r for r in rows if r["alt_m"] == alt]
        opp = [r for r in rs if r["opportunity"]]
        found = [r for r in opp if r["found"]]
        half = sum(r["half_width_m"] for r in rs) / len(rs)
        bins = defaultdict(lambda: [0, 0])
        for r in opp:
            b = min(9, int(10 * abs(r["offset_m"]) / half))
            bins[b][0] += 1
            bins[b][1] += r["found"]
        missed = sorted(abs(r["offset_m"]) for r in opp if not r["found"])
        all_off = sorted(abs(r["offset_m"]) for r in opp)
        clean_to = max([o for o in all_off if not missed or o < missed[0]], default=0.0)
        fr = sorted(r["frames"] for r in found)
        err = [r["pos_err_m"] for r in found if r["pos_err_m"] is not None]
        per_marker = defaultdict(lambda: [0, 0])
        for r in opp:
            per_marker[r["marker_id"]][0] += 1
            per_marker[r["marker_id"]][1] += r["found"]
        out[f"{alt:g}"] = {
            "passes": len(rs), "opportunities": len(opp), "found": len(found),
            "rate_pct": round(100.0 * len(found) / len(opp), 1) if opp else None,
            "markers": len(per_marker), "min_opportunities_per_marker": min((v[0] for v in per_marker.values()), default=0),
            "markers_with_a_miss": sorted(k for k, v in per_marker.items() if v[1] < v[0]),
            "frames_per_found_marker": {"min": fr[0], "median": fr[len(fr) // 2], "max": fr[-1]} if fr else None,
            "pos_err_m": {"mean": round(sum(err) / len(err), 2), "max": round(max(err), 2)} if err else None,
            "half_footprint_m": round(half, 1),
            "found_by_offset_share": {f"{b * 10}-{b * 10 + 10}%": f"{v[1]}/{v[0]}" for b, v in sorted(bins.items())},
            "every_opportunity_found_out_to_m": round(clean_to, 1),
            "first_miss_at_m": round(missed[0], 1) if missed else None,
            "found_without_a_full_second_in_view": sum(1 for r in rs if not r["opportunity"] and r["found"]),
            "mean_speed_mps": round(sum(r["speed_mps"] for r in rs) / len(rs), 2)}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--out")
    a = ap.parse_args()
    cfg = load_config()
    rows, meta = [], []
    for rd in a.runs:
        r, run = score_run(rd, cfg)
        rows += r
        meta.append({"run": os.path.basename(rd), "camera": run["camera"], "image": run["image"], "rtf": run["rtf"],
                     "detect_ms_per_frame": run["detect_ms_per_frame"], "frames_per_sim_s": run["frames_per_sim_s"],
                     "alts_m": run["alts_m"], "ok": run["ok"]})
    by_cam = defaultdict(list)
    for r in rows:
        by_cam[r["image"]].append(r)
    out = {"runs": meta, "by_camera": {cam: summarise(rs) for cam, rs in by_cam.items()}}
    for cam, s in out["by_camera"].items():
        print(f"camera {cam}")
        print(f"  {'alt':>4} {'opp':>4} {'found':>5} {'rate':>6} {'frames min/med':>14} {'err mean/max':>13} {'half fp':>7} {'clean to':>8} {'1st miss':>8}")
        for alt, v in s.items():
            f, e = v["frames_per_found_marker"], v["pos_err_m"]
            print(f"  {alt:>4} {v['opportunities']:>4} {v['found']:>5} {str(v['rate_pct']):>6} "
                  f"{(str(f['min']) + '/' + str(f['median'])) if f else '-':>14} {(str(e['mean']) + '/' + str(e['max'])) if e else '-':>13} "
                  f"{v['half_footprint_m']:>7} {v['every_opportunity_found_out_to_m']:>8} {str(v['first_miss_at_m']):>8}")
    if a.out:
        json.dump({"summary": out, "passes": rows}, open(a.out, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
