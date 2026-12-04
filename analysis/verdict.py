#!/usr/bin/env python3
"""
verdict.py - ONE verdict for a finished run, against the organisers' absolute limits (T12, 2 Dec).

    python3 -m analysis.verdict RUN_DIR KIT_DIR [--json OUT] [--cameras auto|on|off]

Run AFTER the run (fair play: it reads the kit's pose log and ground truth). Inside the kit's container
(the pose log is a ROS 2 bag). RUN_DIR = our run folder (summary.json, team_log/, pois.csv, telemetry.csv,
manifest.json, plan.json); KIT_DIR = the kit's run folder (bag/, ground_truth.json).

ABSOLUTE limits (a run FAILS on any of them):
  A1  R_SAFE in 3D between every two airborne drones, on the kit's 10 Hz pose log
  A2  every airborne drone has a radio path to the GCS (hops <= R_COMM), on the kit's poses
  A3  every drone inside the geofence (the mission's own fence from the run's manifest; z <= z_max)
  A4  no flight longer than T_MAX_BATTERY (kit poses: airborne from leaving to touching the ground)
  A5  every marker of the world reported with its id and an image, each at the GCS within report_limit_s of
      its detection (our team log and pois.csv; ground truth only to know which ids exist). Camera-off: N/A
  A6  nothing COMMANDED above the declared speed cap (our telemetry's commanded velocity); the kit-log
      overshoot is reported, not failed
WARNINGS (our stricter checks; never a fail): W1 pair under R_SAFE + margin; W2 landing / taking off within
parked_min_m of a parked drone; W3 a flight over plan_battery_frac x T_MAX; W4 landing off its own pad;
W5 kit speed peak over 1 s above the flag; W6 our sweep-after-the-last-marker check.

Verdict line: "PASS", "PASS with N warnings: ...", or "FAIL: A1 ..., A4 ...". Every number in the output
names where it is from. R_SAFE / R_COMM / T_MAX come from the run's summary.json "params" (the values the
mission flew with), else test/params.yaml; the rest from analysis/verdict.yaml. Nothing is set in this file.
"""
import argparse
import collections
import csv
import json
import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)


def load(run_dir):
    cfg = yaml.safe_load(open(os.path.join(HERE, "verdict.yaml")))
    s = json.load(open(os.path.join(run_dir, "summary.json")))
    params = s.get("params") or yaml.safe_load(open(os.path.join(REPO, "test", "params.yaml")))
    return cfg, s, {k: float(params[k]) for k in ("R_SAFE", "R_COMM", "T_MAX_BATTERY")}


def kit_tracks(kit_dir):
    from analysis.speed_check import read_kit_bag          # (ROS 2 bag reader; the kit's true positions)
    return read_kit_bag(kit_dir)


def fence_of(run_dir, area=None):
    """The mission's own geofence for this run's world (the manifest the run flew). area: "rectangle" (D72,
    the 1 km entry) or "corridor" (D48 c: forest + the +-21 m strip, the 500 m entry); None = the config's."""
    from mission.safety import fence_from_config
    from mission.settings import load_config
    from mission.world import apply_world
    cfg = load_config()
    if area:
        cfg["geofence"] = dict(cfg["geofence"], area=area, corridor_shape="strip")
    cfg = apply_world(cfg, json.load(open(os.path.join(run_dir, "manifest.json"))))
    return fence_from_config(cfg)


def bins(tracks, dt):
    """{bin: {drone: (x, y, z)}} - the 10 Hz samples of every drone matched by time."""
    out = collections.defaultdict(dict)
    for n, tr in tracks.items():
        for t, x, y, z in tr:
            out[round(t / dt)][n] = (x, y, z)
    return out


def flights(tracks, air):
    """{drone: [(t_up, t_down)]} from the kit's poses: airborne = above `air`."""
    out = {}
    for n, tr in tracks.items():
        f, up = [], None
        for t, x, y, z in tr:
            if z > air and up is None:
                up = t
            elif z <= air and up is not None:
                f.append((up, t))
                up = None
        if up is not None:
            f.append((up, tr[-1][0]))
        out[n] = f
    return out


def verdict(run_dir, kit_dir, cameras="auto", fence_area=None, speed_cap=None):
    cfg, summ, P = load(run_dir)
    A, W = cfg["absolute"], cfg["warnings"]
    air, dt = float(A["airborne_above_m"]), float(A["sample_dt_s"])
    res = {"run": run_dir, "kit": kit_dir, "params": P, "params_from": "summary.json" if summ.get("params") else "test/params.yaml",
           "absolute": {}, "warnings": {}}
    tracks = {n: tr for n, tr in kit_tracks(kit_dir).items() if tr}
    man = json.load(open(os.path.join(run_dir, "manifest.json")))
    names = {v["name"] for v in man["vehicles"]}
    tracks = {n: tr for n, tr in tracks.items() if n in names}
    gx, gy = (float(v) for v in man["gcs"]["pose_enu"][:2])
    gcs = (gx, gy, float(A["gcs_antenna_m"]))
    B = bins(tracks, dt)

    # A1 separation / W1 margin / W2 parked, at every 10 Hz sample of the kit
    worst, worst_w2, first_bad, n_bad, n_w1 = (math.inf, None), (math.inf, None), None, 0, 0
    for b in sorted(B):
        s = B[b]
        up = {n: p for n, p in s.items() if p[2] > air}
        ns = sorted(up)
        for i, a in enumerate(ns):
            for c in ns[i + 1:]:
                d = math.dist(up[a], up[c])
                if d < worst[0]:
                    worst = (d, (a, c, round(b * dt, 1)))
                if d < P["R_SAFE"]:
                    n_bad += 1
                    first_bad = first_bad or (round(d, 2), a, c, round(b * dt, 1))
                elif d < P["R_SAFE"] + float(W["margin_m"]):
                    n_w1 += 1
            for c, q in s.items():                           # W2: airborne near a drone on the ground
                if q[2] <= air and c != a:
                    d = math.dist(up[a], q)
                    if d < worst_w2[0]:
                        worst_w2 = (d, (a, c, round(b * dt, 1)))
    res["absolute"]["A1_separation"] = {"pass": n_bad == 0, "closest_m": round(worst[0], 2), "where": worst[1],
                                        "samples_under_R_SAFE": n_bad, "first": first_bad,
                                        "seconds_under_R_SAFE": round(n_bad * dt, 1), "source": "kit 10 Hz pose log"}
    res["warnings"]["W1_margin"] = {"warn": worst[0] < P["R_SAFE"] + float(W["margin_m"]),
                                    "limit_m": P["R_SAFE"] + float(W["margin_m"]), "closest_m": round(worst[0], 2),
                                    "pair_samples_under": n_w1}
    res["warnings"]["W2_parked"] = {"warn": worst_w2[0] < float(W["parked_min_m"]), "limit_m": float(W["parked_min_m"]),
                                    "closest_m": round(worst_w2[0], 2) if worst_w2[1] else None, "where": worst_w2[1]}

    # A2 radio path for every airborne drone at every sample (hops <= R_COMM, on the kit's positions)
    cut = collections.Counter()
    first_cut = None
    rc = P["R_COMM"]
    for b in sorted(B):
        s = B[b]
        up = [n for n, p in s.items() if p[2] > air]
        if not up:
            continue
        nodes = dict(s) if A["relay_through_parked"] else {n: s[n] for n in up}
        seen, todo = set(), [("GCS", gcs)]
        while todo:
            n, p = todo.pop()
            for m, q in nodes.items():
                if m not in seen and math.dist(p, q) <= rc:
                    seen.add(m)
                    todo.append((m, q))
        for n in up:
            if n not in seen:
                cut[n] += 1
                first_cut = first_cut or (n, round(b * dt, 1))
    res["absolute"]["A2_connectivity"] = {"pass": not cut, "seconds_without_path": {n: round(c * dt, 1) for n, c in cut.items()},
                                          "first": first_cut, "relay_through_parked": bool(A["relay_through_parked"]),
                                          "source": "kit 10 Hz pose log, hops <= R_COMM"}

    # A3 geofence
    fence = fence_of(run_dir, fence_area)
    res["fence"] = fence_area or "config"
    out = collections.Counter()
    first_out = None
    for n, tr in tracks.items():
        for t, x, y, z in tr:
            if z > air and not fence.contains(x, y, z):
                out[n] += 1
                first_out = first_out or (n, round(t, 1), round(x, 1), round(y, 1), round(z, 1))
    res["absolute"]["A3_geofence"] = {"pass": not out, "seconds_outside": {n: round(c * dt, 1) for n, c in out.items()},
                                      "first": first_out, "source": "kit 10 Hz pose log, the run's own fence"}

    # A4 / W3 flight time (kit poses)
    fl = flights(tracks, air)
    tmax, plan = P["T_MAX_BATTERY"] * 60.0, float(W["plan_battery_frac"]) * P["T_MAX_BATTERY"] * 60.0
    longest = max(((b - a, n, round(a, 1)) for n, f in fl.items() for a, b in f), default=(0.0, None, None))
    over = [(n, round(b - a, 1)) for n, f in fl.items() for a, b in f if b - a > tmax]
    over_plan = [(n, round(b - a, 1)) for n, f in fl.items() for a, b in f if b - a > plan]
    res["absolute"]["A4_battery"] = {"pass": not over, "limit_s": tmax, "longest_s": round(longest[0], 1),
                                     "longest_drone": longest[1], "over": over, "flights": sum(len(f) for f in fl.values()),
                                     "source": "kit 10 Hz pose log (airborne above %.1f m)" % air}
    res["warnings"]["W3_plan_battery"] = {"warn": bool(over_plan), "limit_s": plan, "over": over_plan}

    # A5 markers
    cam = cameras
    if cam == "auto":
        cam = "off" if (summ.get("cameras") in (None, False) and not os.path.exists(os.path.join(run_dir, "pois.csv"))) else \
              ("on" if (summ.get("cameras") or {}) not in (False, None, {}) else "off")
    if cam == "off":
        res["absolute"]["A5_markers"] = {"pass": None, "note": "cameras off: not applicable"}
    else:
        gt = json.load(open(os.path.join(kit_dir, "ground_truth.json")))
        ids = sorted({int((r.get("marker") or {}).get("aruco_id")) for r in (gt.get("rois") or [])
                      if (r.get("marker") or {}).get("aruco_id") is not None})
        want = ids or list(range(int(A["markers"])))
        rep = {}
        for l in open(os.path.join(run_dir, "team_log", "mission.jsonl")):
            r = json.loads(l)
            if r.get("kind") == "report":
                # the 1 km kit's LOGGING.md: one "image" (path under team_log/); the pre-24-Nov kit's team log
                # (the 500 m entry): "images" (file names under the run's images/ folder). Either counts if the file exists.
                files = ([os.path.join(run_dir, "team_log", r["image"])] if r.get("image") else []) + \
                        [os.path.join(run_dir, "images", f) for f in (r.get("images") or [])]
                ok = any(os.path.exists(f) for f in files)
                rep[int(r["marker_id"])] = rep.get(int(r["marker_id"]), False) or ok
        lat = {}
        for r in csv.DictReader(open(os.path.join(run_dir, "pois.csv"))):
            if r.get("fake", "0") in ("0", "", "False"):
                i = int(r["report_id"])
                lat[i] = min(lat.get(i, math.inf), float(r["receive_time_s"]) - float(r["detect_time_s"]))
        missing = [i for i in want if i not in rep]
        no_img = [i for i in want if i in rep and not rep[i]]
        late = {i: round(v, 2) for i, v in lat.items() if v > float(A["report_limit_s"])}
        res["absolute"]["A5_markers"] = {"pass": not missing and not no_img and not late, "markers_in_world": len(want),
                                         "reported": len([i for i in want if i in rep]), "missing": missing, "without_image": no_img,
                                         "late": late, "worst_detection_to_gcs_s": round(max(lat.values()), 2) if lat else None,
                                         "false_ids": sorted(set(rep) - set(want)),
                                         "source": "team_log/mission.jsonl, pois.csv; ids from the kit's ground_truth.json"}

    # A6 commanded speed (our telemetry's commanded velocity) / W5 kit peak
    cap, cmd = float(speed_cap if speed_cap is not None else A["speed_cap_mps"]), (0.0, None)
    tel = os.path.join(run_dir, "telemetry.csv")
    for r in csv.DictReader(open(tel)):
        try:
            v = math.sqrt(float(r["cmd_vx"]) ** 2 + float(r["cmd_vy"]) ** 2 + float(r["cmd_vz"] or 0) ** 2)
        except (ValueError, KeyError, TypeError):
            continue
        if v > cmd[0]:
            cmd = (v, (r["drone"], round(float(r["t_common_s"]), 1)))
    peak = (0.0, None)
    for n, tr in tracks.items():
        j = 0
        for i in range(len(tr)):
            while j < len(tr) and tr[j][0] - tr[i][0] < 1.0:
                j += 1
            if j < len(tr):
                v = math.dist(tr[i][1:3], tr[j][1:3]) / (tr[j][0] - tr[i][0])
                if v > peak[0]:
                    peak = (v, (n, round(tr[i][0], 1)))
    res["absolute"]["A6_commanded_speed"] = {"pass": cmd[0] <= cap + 1e-6, "cap_mps": cap, "max_commanded_mps": round(cmd[0], 2),
                                             "where": cmd[1], "kit_peak_1s_mps": round(peak[0], 2), "kit_peak_where": peak[1],
                                             "source": "telemetry.csv cmd_v*, kit 10 Hz pose log (1 s window)"}
    res["warnings"]["W5_kit_speed"] = {"warn": peak[0] > float(W["kit_speed_flag_mps"]), "flag_mps": float(W["kit_speed_flag_mps"]),
                                       "kit_peak_1s_mps": round(peak[0], 2)}

    # W4 landing on the own pad (last ground position after each flight vs the plan's home pad)
    plan_j = json.load(open(os.path.join(run_dir, "plan.json")))
    home = {**(plan_j.get("spawn_pads") or {}), **(plan_j.get("home_pads") or {})}
    off = []
    for n, f in fl.items():
        tr = tracks[n]
        for a, b in f:
            k = next((p for p in tr if p[0] >= b), None)
            if k and n in home:
                d = math.dist(k[1:3], home[n][:2])
                if d > float(W["pad_tolerance_m"]):
                    off.append((n, round(b, 1), round(d, 2)))
    res["warnings"]["W4_pad"] = {"warn": bool(off), "tolerance_m": float(W["pad_tolerance_m"]), "off_pad": off,
                                 "note": "against the plan's home pads; a drone sent to another pad on purpose shows here too"}

    # W6 sweep after the last marker (our own check's verdict)
    tc = os.path.join(run_dir, "t7r2_check.json")
    sw = (json.load(open(tc)).get("checks") or {}).get("sweep_window") if os.path.exists(tc) else None
    res["warnings"]["W6_sweep"] = {"warn": bool(W["sweep_check"]) and sw is not None and not sw.get("pass"),
                                   "check": sw if sw is None else {k: sw.get(k) for k in ("pass", "sweeps", "need")}}

    fails = [k.split("_")[0] for k, v in res["absolute"].items() if v.get("pass") is False]
    warns = [k for k, v in res["warnings"].items() if v.get("warn")]
    if fails:
        res["verdict"] = "FAIL: " + ", ".join(f"{k} ({_why(res['absolute'], k)})" for k in fails)
    elif warns:
        res["verdict"] = f"PASS with {len(warns)} warning{'s' if len(warns) > 1 else ''}: " + ", ".join(warns)
    else:
        res["verdict"] = "PASS"
    return res


def _why(a, k):
    v = next(x for n, x in a.items() if n.startswith(k))
    if k == "A1":
        return f"closest {v['closest_m']} m, {v['seconds_under_R_SAFE']} s under R_SAFE"
    if k == "A2":
        return f"{sum(v['seconds_without_path'].values())} drone-s without a path, first {v['first']}"
    if k == "A3":
        return f"first outside {v['first']}"
    if k == "A4":
        return f"{len(v['over'])} flights over {v['limit_s']:.0f} s, longest {v['longest_s']} s"
    if k == "A5":
        return f"{v['reported']} of {v['markers_in_world']}, missing {v['missing']}, late {v['late']}"
    if k == "A6":
        return f"commanded {v['max_commanded_mps']} m/s"
    return ""


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("kit_dir")
    ap.add_argument("--json", default=None)
    ap.add_argument("--cameras", default="auto", choices=["auto", "on", "off"])
    ap.add_argument("--speed-cap", type=float, default=None, help="the entry's declared command cap (T8, 500 m: 10, D48 g; default verdict.yaml: 15, D74)")
    ap.add_argument("--fence-area", default=None, choices=["rectangle", "corridor"], help="the fence the run flew (default: the config's)")
    a = ap.parse_args()
    r = verdict(a.run_dir, a.kit_dir, a.cameras, a.fence_area, a.speed_cap)
    out = a.json or os.path.join(a.run_dir, "verdict.json")
    try:
        json.dump(r, open(out, "w"), indent=1, default=str)
    except OSError as e:                                  # say so: a silent skip lost the first verdict files
        print(f"WARNING: verdict file not written ({out}): {e}", file=sys.stderr)
    print(r["verdict"])
    for k, v in {**r["absolute"], **r["warnings"]}.items():
        print(f"  {k:22s} " + json.dumps({x: y for x, y in v.items() if x != 'source'}, default=str)[:300])
    sys.exit(0 if r["verdict"].startswith("PASS") else 1)
