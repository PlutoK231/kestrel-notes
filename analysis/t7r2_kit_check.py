#!/usr/bin/env python3
"""
t7r2_kit_check.py - the T7r2 acceptance checks judged on the ORGANISERS' pose log (10 Hz true
positions), for simulator runs (lab and camera missions). Task T7r2 review 1: "kit-log checks
for speed, separation, hops and pads".

Analysis only: run AFTER the run and after 'uavsim down' (it reads the kit's run log, which
mission code must never read during a run - CLAUDE.md rule 3). Needs ROS 2 (run it inside
the simulator container).

    python3 -m analysis.t7r2_kit_check runs/<our run folder> uavsim/uavsim_runs/<kit folder>

How it works:
  1. The kit's clock and ours are lined up (kit = ours + offset, fitted on one surveyor's
     y(t) as in t6b_score).
  2. A copy of our run folder is made in which every telemetry row's x, y, z (and vx, vy, vz)
     are replaced by the kit's TRUE position at that moment. Roles, states, commands and
     batteries stay ours. analysis.t7r2_check then runs unchanged on that copy, so the
     separation, geofence, hops, pads, landing and sortie checks are judged on true
     positions with exactly the same rules as our own check.
  3. Extra checks straight on the full 10 Hz kit log (no thinning):
       separation_10hz   every two airborne drones >= R_SAFE at every kit sample (a killed
                         drone is left out from its kill on)
       landed_kit        every landing within 1 m of its pad (kit position 3 s after "landed")
       speed_kit         the kit-log peak speed per drone (D48 g: no limit, flag > 12 m/s)
Writes t7r2_kit_check.json into our run folder and prints a short summary.
"""

import bisect
import csv
import gzip
import json
import math
import os
import shutil
import sys
import tempfile

from analysis.speed_check import read_kit_bag, summarise
from analysis.t6p_passes import best_offset
from mission.settings import load_config

AIRBORNE_M = 1.0          # kit z above this = airborne (a parked drone sits at about 0.2 m)


def _interp(track, ts, t):
    """(x, y, z, vx, vy, vz) of a kit track at time t (linear), or None outside it."""
    i = bisect.bisect_left(ts, t)
    if i <= 0 or i >= len(track):
        return None
    (t0, x0, y0, z0), (t1, x1, y1, z1) = track[i - 1], track[i]
    if t1 - t0 > 1.0:                       # a gap in the log: no fair value
        return None
    a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
    dt = max(t1 - t0, 1e-6)
    return (x0 + a * (x1 - x0), y0 + a * (y1 - y0), z0 + a * (z1 - z0),
            (x1 - x0) / dt, (y1 - y0) / dt, (z1 - z0) / dt)


def _telemetry_rows(run_dir):
    for name in ("telemetry.csv.gz", "telemetry.csv"):
        p = os.path.join(run_dir, name)
        if os.path.exists(p):
            f = gzip.open(p, "rt", newline="") if p.endswith(".gz") else open(p, newline="")
            with f:
                r = csv.DictReader(f)
                return r.fieldnames, list(r)
    raise FileNotFoundError(f"no telemetry in {run_dir}")


def main(run_dir, kit_dir):
    from analysis.t7r2_check import check_run
    cfg = load_config()
    kit = read_kit_bag(kit_dir)
    fields, rows = _telemetry_rows(run_dir)
    surveyor = next(r["drone"] for r in rows if r["role"] == "surveyor" and r["drone"] in kit)
    ours = [(float(r["t_common_s"]), float(r["y"])) for r in rows if r["drone"] == surveyor]
    offset, rms = best_offset(kit[surveyor], ours)
    kts = {n: [p[0] for p in tr] for n, tr in kit.items()}

    # ----- 2. our checks on a copy whose positions are the kit's ------------------------------
    tmp = tempfile.mkdtemp(prefix="t7r2_kit_")
    missing = 0
    try:
        for f in os.listdir(run_dir):
            src = os.path.join(run_dir, f)
            if not f.startswith("telemetry.csv"):           # files and folders (team_log/)
                os.symlink(os.path.abspath(src), os.path.join(tmp, f))
        with gzip.open(os.path.join(tmp, "telemetry.csv.gz"), "wt", newline="") as out:
            w = csv.DictWriter(out, fieldnames=fields)
            w.writeheader()
            for r in rows:
                n = r["drone"]
                p = _interp(kit[n], kts[n], float(r["t_common_s"]) + offset) if n in kit else None
                if p is None:
                    missing += 1
                else:
                    r = dict(r, x=f"{p[0]:.3f}", y=f"{p[1]:.3f}", z=f"{p[2]:.3f}",
                             vx=f"{p[3]:.3f}", vy=f"{p[4]:.3f}", vz=f"{p[5]:.3f}")
                w.writerow(r)
        ours_on_kit = check_run(tmp, write=False)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    # ----- 3. straight on the 10 Hz kit log ----------------------------------------------------
    summ = json.load(open(os.path.join(run_dir, "summary.json")))
    start = next(json.loads(l) for l in open(os.path.join(run_dir, "events.jsonl")) if '"run_start"' in l)
    r_safe = start["params"]["R_SAFE"]
    kill_kit_t = {n: k["t"] + offset for n, k in (summ.get("killed") or {}).items()}
    names = sorted(n for n in kit if n in {r["drone"] for r in rows})
    # one common 10 Hz time grid (the kit stamps every drone in the same message)
    grid = sorted({round(t, 2) for n in names for t in kts[n]})
    # Judged only while our program was running (up to its last telemetry row). After a breach
    # stop the program ends and the autopilots' own failsafe lands every drone straight down
    # where it is (lab run, 22 Nov: one landed onto a relay waiting below it, 2.3 m): reported
    # as after_program_end, not judged as mission flying.
    t_prog_end = max(float(r["t_common_s"]) for r in rows) + offset
    worst = (math.inf, None, None)
    worst_after = (math.inf, None, None)
    for t in grid:
        pts = []
        for n in names:
            if n in kill_kit_t and t >= kill_kit_t[n]:
                continue
            p = _interp(kit[n], kts[n], t)
            if p is not None and p[2] > AIRBORNE_M:
                pts.append((n, p[:3]))
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                d = math.dist(pts[i][1], pts[j][1])
                if t > t_prog_end:
                    if d < worst_after[0]:
                        worst_after = (d, round(t - offset, 2), (pts[i][0], pts[j][0]))
                elif d < worst[0]:
                    worst = (d, round(t - offset, 2), (pts[i][0], pts[j][0]))
    landed_bad, landed_n = [], 0
    for l in open(os.path.join(run_dir, "events.jsonl")):
        if '"landed"' not in l:
            continue
        e = json.loads(l)
        if e["kind"] != "landed" or not e.get("pad") or e["node"] not in kit:
            continue
        landed_n += 1
        p = _interp(kit[e["node"]], kts[e["node"]], e["t_common_s"] + offset + 3.0)
        if p is None:
            continue
        off = math.dist(p[:2], e["pad"][:2])
        if off > 1.0:
            landed_bad.append([e["node"], round(e["t_common_s"], 1), round(off, 2)])
    # a killed drone falls (crash kill): its track counts only up to the kill
    speeds = summarise({n: [p for p in kit[n] if n not in kill_kit_t or p[0] < kill_kit_t[n]] for n in names}, 0.1)
    peak = max(((v["over_0.1s"]["horizontal"]["max_mps"], n, v["over_0.1s"]["horizontal"]["at_sim_s"])
                for n, v in speeds.items()), default=(0.0, None, None))
    peak3 = max(((v["over_0.1s"]["3d"]["max_mps"], n) for n, v in speeds.items()), default=(0.0, None))
    peak1 = max(((v["over_1s"]["horizontal"]["max_mps"], n) for n, v in speeds.items()), default=(0.0, None))
    flag = cfg.get("kit_log_flag_mps", 12.0)
    extra = {
        "separation_10hz": {"pass": worst[0] >= r_safe - 1e-6, "airborne_min_m": round(worst[0], 2),
                            "at_common_s": worst[1], "pair": worst[2], "r_safe_m": r_safe,
                            "program_end_common_s": round(t_prog_end - offset, 2),
                            "after_program_end": {"airborne_min_m": round(worst_after[0], 2) if worst_after[1] else None,
                                                  "at_common_s": worst_after[1], "pair": worst_after[2]}},
        "landed_kit": {"pass": not landed_bad, "landings": landed_n, "off_pad_over_1m": landed_bad},
        "speed_kit": {"pass": True, "peak_h_0p1s_mps": peak[0], "drone": peak[1], "at_kit_s": peak[2],
                      "peak_3d_0p1s_mps": peak3[0], "peak_h_1s_mps": peak1[0], "flag_above_mps": flag,
                      "flagged": peak[0] > flag},
    }
    out = {"run": run_dir, "kit": kit_dir, "kit_minus_common_s": round(offset, 3), "offset_fit_rms_m": round(rms, 3),
           "telemetry_rows_without_kit_position": missing,
           "checks_on_kit_positions": ours_on_kit.get("checks", ours_on_kit),
           "kit_10hz": extra}
    on_kit = out["checks_on_kit_positions"]
    # speed_cmd is our COMMANDED speed (from our log, unchanged); connectivity and battery are
    # ours too. Only the position-based checks change meaning on the kit copy.
    out["pass"] = all(c.get("pass", True) for c in on_kit.values()) and all(c["pass"] for c in extra.values())
    out["failed"] = [k for k, c in on_kit.items() if not c.get("pass", True)] + \
                    [k for k, c in extra.items() if not c["pass"]]
    with open(os.path.join(run_dir, "t7r2_kit_check.json"), "w") as f:
        json.dump(out, f, indent=1)
    print(f"kit - ours = {offset:+.2f} s (fit rms {rms:.2f} m); rows without a kit position: {missing}")
    for k, c in on_kit.items():
        print(f"  [kit positions] {k:14s} {'PASS' if c.get('pass', True) else 'FAIL'}  "
              + json.dumps({a: b for a, b in c.items() if a != 'pass'})[:220])
    for k, c in extra.items():
        print(f"  [kit 10 Hz]     {k:14s} {'PASS' if c['pass'] else 'FAIL'}  "
              + json.dumps({a: b for a, b in c.items() if a != 'pass'})[:220])
    print("RESULT:", "PASS" if out["pass"] else "FAIL " + ", ".join(out["failed"]))
    return 0 if out["pass"] else 1


if __name__ == "__main__":
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1], sys.argv[2]))
