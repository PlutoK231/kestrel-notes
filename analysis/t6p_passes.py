#!/usr/bin/env python3
"""
t6p_passes.py - per-pass speed table for a T6p long-pass flight (task T6p).
Analysis only: run AFTER the flight and AFTER tools/sim_down.sh.

    python3 -m analysis.t6p_passes runs/<our T6p run> uavsim/uavsim_runs/<kit run>

For every segment of the schedule (0 = the half pass from y = 0, then full passes):
  * kit-log max horizontal and 3D speed over 0.1 s and 1.0 s differences
    (analysis/speed_check.py max_speeds on that pass's part of the pose log);
  * where in the pass the 0.1 s horizontal peak was: "after turn" (first 20% of the pass
    length), "mid-pass", or "before stop" (last 20%);
  * our own telemetry's peak (3D speed, what the speed loop sees; and horizontal);
  * the gap kit 0.1 s horizontal peak - own peak.
Kit time and our common clock are matched by the offset that best lines up y(t) of the two
logs. Writes t6p_passes.json into our run folder and prints a markdown table.
"""

import bisect
import csv
import json
import os
import sys

from analysis.speed_check import max_speeds, read_kit_bag


def interp(track, t):
    ts = [p[0] for p in track]
    i = bisect.bisect_left(ts, t)
    if i <= 0 or i >= len(track):
        return None
    (t0, *a), (t1, *b) = track[i - 1], track[i]
    f = (t - t0) / (t1 - t0)
    return [u + f * (v - u) for u, v in zip(a, b)]


def best_offset(kit, ours):
    """kit_time = our_time + offset, the offset minimising the y mismatch."""
    sample = ours[::10]
    best = (float("inf"), 0.0)
    for k in range(-500, 501):                     # -5 ... +5 s in 0.01 s steps
        off = k * 0.01
        err, n = 0.0, 0
        for t, y in sample:
            p = interp(kit, t + off)
            if p is not None:
                err += (p[1] - y) ** 2
                n += 1
        if n and err / n < best[0]:
            best = (err / n, off)
    return best[1], best[0] ** 0.5


def main(run_dir, kit_dir):
    sch = json.load(open(os.path.join(run_dir, "schedule.json")))
    tele = list(csv.DictReader(open(os.path.join(run_dir, "telemetry.csv"))))
    kit = read_kit_bag(kit_dir)[sch["drone"]]
    ours = [(float(r["t_common_s"]), float(r["y"])) for r in tele]
    off, rms = best_offset(kit, ours)
    t0, starts, ends = sch["t0"], sch["starts"], sch["starts"][1:] + [sch["duration"]]
    rows = []
    for k, (s, e) in enumerate(zip(starts, ends)):
        a, b = t0 + s, t0 + e
        part = [p for p in kit if a + off <= p[0] <= b + off]
        sp01, sp1 = max_speeds(part, 0.1), max_speeds(part, 1.0)
        tpk = sp01["horizontal"]["at_sim_s"]
        y_start, y_end = part[0][2], part[-1][2]
        y_pk = interp(kit, tpk)[1]
        frac = abs(y_pk - y_start) / max(1e-6, abs(y_end - y_start))
        where = "after turn" if frac < 0.2 else ("before stop" if frac > 0.8 else "mid-pass")
        own = [r for r in tele if a <= float(r["t_common_s"]) <= b]
        own3 = max(float(r["speed_3d"]) for r in own)
        ownh = max(float(r["speed_h"]) for r in own)
        rows.append({"seg": k, "length_m": round(abs(y_end - y_start), 1),
                     "kit_h_0.1": sp01["horizontal"]["max_mps"], "kit_3d_0.1": sp01["3d"]["max_mps"],
                     "kit_h_1.0": sp1["horizontal"]["max_mps"], "kit_3d_1.0": sp1["3d"]["max_mps"],
                     "peak_where": where, "peak_frac": round(frac, 2),
                     "own_3d": round(own3, 3), "own_h": round(ownh, 3),
                     "gap_kit_minus_own3d": round(sp01["horizontal"]["max_mps"] - own3, 3)})
    full = [r for r in rows if r["seg"] >= 1]
    worst = max(max(r["kit_h_0.1"], r["kit_3d_0.1"]) for r in rows)
    gaps = [r["gap_kit_minus_own3d"] for r in full]
    out = {"cruise": sch["cruise"], "kit_time_offset_s": off, "alignment_rms_m": round(rms, 3), "passes": rows,
           "highest_kit_0.1s_mps": worst, "vs_9.5": "below" if worst < 9.5 else "AT OR ABOVE",
           "vs_9.9": "below" if worst <= 9.9 else "ABOVE",
           "gap_full_passes": {"mean": round(sum(gaps) / len(gaps), 3), "max": max(gaps), "min": min(gaps)}}
    json.dump(out, open(os.path.join(run_dir, "t6p_passes.json"), "w"), indent=1)
    print(json.dumps({k: v for k, v in out.items() if k != "passes"}))
    print("| Pass | Length m | Kit horiz 0.1 s | Kit 3D 0.1 s | Kit horiz 1.0 s | Kit 3D 1.0 s | Peak where | Own 3D peak | Own horiz peak | Kit − own |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        print(f"| {r['seg']}{' (half)' if r['seg'] == 0 else ''} | {r['length_m']} | {r['kit_h_0.1']:.2f} | {r['kit_3d_0.1']:.2f} | "
              f"{r['kit_h_1.0']:.2f} | {r['kit_3d_1.0']:.2f} | {r['peak_where']} ({r['peak_frac']}) | "
              f"{r['own_3d']:.2f} | {r['own_h']:.2f} | {r['gap_kit_minus_own3d']:+.2f} |")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
