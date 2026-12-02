#!/usr/bin/env python3
"""
t6b_score.py - score a finished full mission (task T6b) against the simulator's ground truth.

KEPT OUTSIDE mission/ ON PURPOSE: it reads ground_truth.json, which mission code must
never read (fair play). Run it only AFTER the mission has ended and tools/sim_down.sh.

    python3 -m analysis.t6b_score runs/<our run> uavsim/uavsim_runs/<kit run>

For every marker in ground_truth.json:
  * appear time (kit sim time, and on our common clock);
  * covered: did any surveyor's camera footprint hold the WHOLE plate (marker centre
    whole_plate_margin_m inside every edge, mission.yaml) for >= 1 s after the marker
    appeared, while the line was sweeping? From OUR telemetry (1 Hz rows, interpolated
    to 0.2 s; the lanes are straight lines, so this is accurate);
  * reported: did the GCS receive a report for its id, when, from which drone;
  * position error of the report; time from appearing to reported;
  * for a marker that appeared while the line was sweeping and was not reported, a reason:
      "appeared too late"   the line never passed over it after it appeared;
      "edge of the strip"   only part of the plate was ever in view;
      "tree"                fully in view but the camera never saw it (no sighting at all);
      "not confirmed"       seen, but fewer than 3 frames within 1 s;
      "unknown"             anything else.
It also lists false reports (an id not in the layout, or more than 5 m from the truth) and
the report latency from confirmation (budget 10 s) with the number of images per report.

Kit time and our common clock are lined up by the offset that best matches y(t) of one
surveyor in the kit's pose log and in our telemetry (as in analysis/t6p_passes.py).
Writes t6b_score.json into our run folder and prints a short table.
"""

import csv
import json
import math
import os
import sys

from analysis.t4_score import in_footprint
from mission.logs import open_table
from mission.settings import load_config

FALSE_REPORT_M = 5.0
STEP_S = 0.2            # interpolation step for footprint checks
MIN_IN_VIEW_S = 1.0     # T4b: a pass needs the whole plate in view for >= 1 s
SWEEP_STATES = ("sweeping", "stopping")


def read_table(run_dir, name):
    with open_table(run_dir, name) as f:
        return list(csv.DictReader(f))


def sweep_tracks(tele):
    """{surveyor: [(t, x, y, z, heading)]} for rows while that surveyor was sweeping."""
    tracks = {}
    for r in tele:
        if r["role"] == "surveyor" and r["state"] in SWEEP_STATES:
            tracks.setdefault(r["drone"], []).append(
                (float(r["t_common_s"]), float(r["x"]), float(r["y"]), float(r["z"]), float(r["heading_deg"])))
    return {k: sorted(v) for k, v in tracks.items()}


def densify(track, step=STEP_S, max_gap=1.6):
    """Linear interpolation between telemetry rows (no bridging over gaps > max_gap s)."""
    out = []
    for a, b in zip(track, track[1:]):
        out.append(a)
        dt = b[0] - a[0]
        if dt > max_gap:
            continue
        n = int(dt / step)
        for i in range(1, n):
            f = i * step / dt
            out.append(tuple(a[k] + f * (b[k] - a[k]) for k in range(4)) + (b[4],))
    if track:
        out.append(track[-1])
    return out


def in_view_spans(track, mx, my, after_t, margin, hfov, w_px, h_px, step=STEP_S):
    """[(t0, t1)] spans of >= MIN_IN_VIEW_S where (mx, my) was in this track's footprint."""
    spans, cur = [], None
    for t, x, y, z, hd in track:
        row = {"x": x, "y": y, "z": z, "heading_deg": hd}
        inside = t >= after_t and in_footprint(row, mx, my, hfov, w_px, h_px, margin)
        if inside and cur is not None and t - cur[1] <= 1.5 * step:
            cur[1] = t
        elif inside:
            if cur and cur[1] + step - cur[0] >= MIN_IN_VIEW_S:
                spans.append((cur[0], cur[1] + step))
            cur = [t, t]
        elif cur is not None:
            if cur[1] + step - cur[0] >= MIN_IN_VIEW_S:
                spans.append((cur[0], cur[1] + step))
            cur = None
    if cur and cur[1] + step - cur[0] >= MIN_IN_VIEW_S:
        spans.append((cur[0], cur[1] + step))
    return spans


def kit_offset(run_dir, kit_dir, tele):
    """kit_time = common_time + offset (fit on one surveyor's y(t)); (offset, rms m)."""
    from analysis.speed_check import read_kit_bag
    from analysis.t6p_passes import best_offset
    kit = read_kit_bag(kit_dir)
    surveyor = next(r["drone"] for r in tele if r["role"] == "surveyor")
    ours = [(float(r["t_common_s"]), float(r["y"])) for r in tele if r["drone"] == surveyor]
    return best_offset(kit[surveyor], ours)      # it uses every 10th row: still hundreds


def score(run_dir, gt, offset, cfg=None):
    """Pure scoring (no ROS): gt = ground_truth.json content, offset = kit - common (s)."""
    cfg = cfg or load_config()
    hfov = cfg["camera_hfov_rad"]
    w_px, h_px = cfg["planner"]["image_w_px"], cfg["planner"]["image_h_px"]
    margin = cfg["scoring"]["whole_plate_margin_m"]
    tele = read_table(run_dir, "telemetry")
    pois = read_table(run_dir, "pois")
    sightings = read_table(run_dir, "sightings")
    tracks = {n: densify(tr) for n, tr in sweep_tracks(tele).items()}
    sweep_t = [p[0] for tr in tracks.values() for p in tr]
    sweep_from, sweep_to = (min(sweep_t), max(sweep_t)) if sweep_t else (None, None)

    markers = {}
    for r in gt["rois"]:
        mid = r["marker"]["aruco_id"]
        markers[mid] = {"x": r["marker"]["enu"][0], "y": r["marker"]["enu"][1], "appear_kit_s": r["appear_s"],
                        "appear_common_s": r["appear_s"] - offset}

    first_report = {}
    for p in sorted(pois, key=lambda p: float(p["receive_time_s"])):
        first_report.setdefault(int(p["report_id"]), p)

    rows = []
    for mid, m in sorted(markers.items()):
        a = m["appear_common_s"]
        covered_by, partial_by = [], []
        for n, tr in tracks.items():
            spans = in_view_spans(tr, m["x"], m["y"], a, margin, hfov, w_px, h_px)
            if spans:
                covered_by.append({"drone": n, "t0": round(spans[0][0], 1), "t1": round(spans[0][1], 1)})
            elif in_view_spans(tr, m["x"], m["y"], a, 0.0, hfov, w_px, h_px):
                partial_by.append(n)
        rep = first_report.get(mid)
        row = {"id": mid, "x": round(m["x"], 2), "y": round(m["y"], 2), "appear_kit_s": m["appear_kit_s"],
               "appear_common_s": round(a, 1),
               "appeared_during_sweep": sweep_from is not None and a <= sweep_to,
               "covered": bool(covered_by), "covered_by": covered_by, "partly_in_view_by": partial_by,
               "reported": rep is not None}
        if rep:
            err = math.dist((float(rep["est_x"]), float(rep["est_y"])), (m["x"], m["y"]))
            row.update({"reported_by": rep["drone"], "received_common_s": round(float(rep["receive_time_s"]), 2),
                        "position_error_m": round(err, 2),
                        "appear_to_reported_s": round(float(rep["receive_time_s"]) - a, 1)})
        else:
            seen = [s for s in sightings if int(s["marker_id"]) == mid and float(s["end_t"]) >= a]
            if not row["appeared_during_sweep"]:
                reason = "appeared after the sweep"
            elif not covered_by and not partial_by:
                reason = "appeared too late"
            elif not covered_by:
                reason = "edge of the strip"
            elif not seen:
                reason = "tree"
            elif not any(s["confirmed"] == "1" for s in seen):
                reason = "not confirmed"
            else:
                reason = "unknown"
            row["miss_reason"] = reason
            row["sightings_after_appear"] = len(seen)
        rows.append(row)

    false_reports = []
    for p in pois:
        mid = int(p["report_id"])
        if mid not in markers:
            false_reports.append({"id": mid, "why": "id not in the layout"})
            continue
        e = math.dist((float(p["est_x"]), float(p["est_y"])), (markers[mid]["x"], markers[mid]["y"]))
        if e > FALSE_REPORT_M:
            false_reports.append({"id": mid, "why": f"{e:.1f} m from the truth"})

    lat = []
    for p in pois:
        v = p.get("latency_from_confirm_s")
        lat.append({"id": int(p["report_id"]), "drone": p["drone"],
                    "latency_from_confirm_s": round(float(v), 3) if v not in (None, "") else None,
                    "latency_from_first_frame_s": round(float(p["latency_s"]), 3),
                    "n_images": int(p["n_images"]) if p.get("n_images") else None,
                    "image_bytes": int(p["image_bytes"])})
    during = [r for r in rows if r["appeared_during_sweep"]]
    return {
        "run": run_dir, "kit_minus_common_s": round(offset, 3), "whole_plate_margin_m": margin,
        "sweep_common_s": [round(sweep_from, 1), round(sweep_to, 1)] if sweep_from is not None else None,
        "markers": rows,
        "during_sweep": {"appeared": len(during), "covered": sum(r["covered"] for r in during),
                         "reported": sum(r["reported"] for r in during),
                         "missed": sum(not r["reported"] for r in during)},
        "reported_total": sum(r["reported"] for r in rows), "of": len(rows),
        "false_reports": false_reports,
        "reports": lat,
        "all_within_10s_of_confirmation": all(x["latency_from_confirm_s"] is not None
                                              and x["latency_from_confirm_s"] <= 10.0 for x in lat),
        "all_with_both_images": all(x["n_images"] == 2 for x in lat),
    }


def main(run_dir, kit_dir):
    gt = json.load(open(os.path.join(kit_dir, "ground_truth.json")))
    tele = read_table(run_dir, "telemetry")
    offset, rms = kit_offset(run_dir, kit_dir, tele)
    out = score(run_dir, gt, offset)
    out["kit_dir"], out["offset_fit_rms_m"] = kit_dir, round(rms, 3)
    with open(os.path.join(run_dir, "t6b_score.json"), "w") as f:
        json.dump(out, f, indent=1)
    print(f"kit time = our common time + {offset:.2f} s (fit rms {rms:.2f} m); sweep {out['sweep_common_s']}")
    print("| id | appear (common s) | during sweep | covered | reported | by | error m | appear->reported s | miss reason |")
    print("|---|---|---|---|---|---|---|---|---|")
    for r in out["markers"]:
        print(f"| {r['id']} | {r['appear_common_s']} | {'yes' if r['appeared_during_sweep'] else 'no'} | "
              f"{'yes' if r['covered'] else 'no'} | {'yes' if r['reported'] else 'no'} | {r.get('reported_by', '')} | "
              f"{r.get('position_error_m', '')} | {r.get('appear_to_reported_s', '')} | {r.get('miss_reason', '')} |")
    print(json.dumps({k: out[k] for k in ("during_sweep", "reported_total", "of", "false_reports",
                                          "all_within_10s_of_confirmation", "all_with_both_images")}, indent=1))
    print("reports:", json.dumps(out["reports"]))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
