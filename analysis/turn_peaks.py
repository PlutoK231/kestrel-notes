#!/usr/bin/env python3
"""
turn_peaks.py - each surveyor's speed just after every sweep turn, with its lag behind the
shared schedule at that turn (task T6d, decision D29). Analysis only: run AFTER the run.

    python3 -m analysis.turn_peaks runs/<our run> [uavsim/uavsim_runs/<kit run>]

For every "turn_lag" event (written by MissionSurveyor.on_turn at the start of each pass):
  * the lag (m; + = behind the schedule, - = ahead) and the drone's speed at the turn;
  * the peak horizontal speed in the first `--after` (15) sim seconds after the turn and over
    the whole pass, from the KIT's 10 Hz pose log (0.1 s differences) when its folder is
    given, otherwise from our telemetry (0.2 s differences, dry runs).
It also checks the D29 acceptance rule "the lag never grows from one turn to the next"
(turns after the first, 0.05 m tolerance for measurement noise).
Writes turn_peaks.json into our run folder and prints a markdown table.
"""

import csv
import json
import os
import sys
from collections import defaultdict

from analysis.speed_check import max_speeds, read_kit_bag
from analysis.t6p_passes import best_offset
from mission.logs import open_table

AFTER_S = 15.0
GROW_TOL_M = 0.05


def main(run_dir, kit_dir=None):
    turns = defaultdict(list)
    with open(os.path.join(run_dir, "events.jsonl")) as f:
        for line in f:
            e = json.loads(line)
            if e.get("kind") == "turn_lag":
                turns[e["node"]].append(e)
    tele = defaultdict(list)
    with open_table(run_dir, "telemetry") as f:
        for r in csv.DictReader(f):
            tele[r["drone"]].append((float(r["t_common_s"]), float(r["x"]), float(r["y"]), float(r["z"])))
    kit = read_kit_bag(kit_dir) if kit_dir else None
    rows, grows = [], []
    for name in sorted(turns, key=lambda n: int(n.rsplit("_", 1)[-1]) if n.rsplit("_", 1)[-1].isdigit() else n):
        ev = sorted(turns[name], key=lambda e: e["t_common_s"])
        if kit:
            track = kit[name]
            off, _rms = best_offset(track, [(t, y) for t, _x, y, _z in tele[name]])
            win = 0.1
        else:
            # our telemetry: 5 Hz in dry runs, 1 Hz in flights -> difference over one row
            track, off = tele[name], 0.0
            gaps = sorted(b[0] - a[0] for a, b in zip(track, track[1:]) if b[0] > a[0])
            win = max(0.2, round(gaps[len(gaps) // 2], 1)) if gaps else 0.2
        for k, e in enumerate(ev):
            t = e["t_common_s"]
            t_next = ev[k + 1]["t_common_s"] if k + 1 < len(ev) else t + 120.0
            after = [p for p in track if t + off <= p[0] <= t + off + AFTER_S]
            whole = [p for p in track if t + off <= p[0] <= t_next + off]
            pa = max_speeds(after, win)["horizontal"]["max_mps"] if len(after) > 2 else None
            pw = max_speeds(whole, win)["horizontal"]["max_mps"] if len(whole) > 2 else None
            rows.append({"drone": name, "seg": e["seg"], "t": round(t, 1), "lag_m": e["lag_m"],
                         "speed_at_turn_mps": e.get("speed_mps"), "peak_after_turn_mps": pa, "peak_pass_mps": pw})
        lags = [abs(e["lag_m"]) for e in ev[1:]]           # the first "turn" is the START
        for a, b in zip(lags, lags[1:]):
            if b > a + GROW_TOL_M:
                grows.append({"drone": name, "from_m": a, "to_m": b})
    later = [r for r in rows if r["seg"] >= 1]
    out = {"source": "kit pose log (0.1 s)" if kit else f"our telemetry ({win:g} s)", "after_turn_s": AFTER_S,
           "turns": rows,
           "largest_lag_m": max((abs(r["lag_m"]) for r in later), default=None),
           "highest_peak_after_turn_mps": max((r["peak_after_turn_mps"] or 0 for r in later), default=None),
           "lag_never_grows": not grows, "lag_grew": grows}
    with open(os.path.join(run_dir, "turn_peaks.json"), "w") as f:
        json.dump(out, f, indent=1)
    print(json.dumps({k: v for k, v in out.items() if k != "turns"}))
    print("| Drone | Pass | Lag at turn (m) | Speed at turn | Peak first 15 s | Peak whole pass |")
    print("|---|---|---|---|---|---|")
    for r in rows:
        print(f"| {r['drone'].replace('ardupilot_iris_gimbal_', '#')} | {r['seg']} | {r['lag_m']:+.2f} | "
              f"{r['speed_at_turn_mps']} | {r['peak_after_turn_mps']} | {r['peak_pass_mps']} |")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
