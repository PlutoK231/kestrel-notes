#!/usr/bin/env python3
"""
lab_check.py - the recall lab's extra checks (task T6j, section 4). Analysis only: run AFTER
the run (it reads our own run folder; the kit log is checked by speed_check and t6a_check).

    python3 -m analysis.lab_check runs/<run folder> [uavsim/uavsim_runs/<kit folder>]

Writes lab_check.json in the run folder and prints it:
  * longest_no_path_s: the longest stretch any drone had no radio path to the GCS between its
    take-off and its landing (connectivity.csv rows, one per drone per log tick). On a
    disturbance run this must stay <= 10 s (T6j 4); otherwise connectivity must be 100 %.
  * freezes: drones that did not land (still armed, or not on the ground at the end), and
    safety holds that never ended or lasted more than FREEZE_HOLD_S. Any freeze fails the run.
    (A take-off wait ends at take-off, a trip-home hold ends at a give-way: T6j round 2.)
  * give_ways (D34 b), lab disturbances that happened (lab_radio_set / lab_stall events),
    the landing duration after RECALL and the end reason.
"""

import csv
import json
import os
import sys

FREEZE_HOLD_S = 60.0          # a hold this long counts as a freeze


def main(run_dir, kit_dir=None):
    s = json.load(open(os.path.join(run_dir, "summary.json")))
    events = [json.loads(l) for l in open(os.path.join(run_dir, "events.jsonl"))]
    # each drone's airborne window: its first take-off to its landing (events)
    up, down = {}, {}
    for e in events:
        if e["kind"] == "takeoff" and e.get("node") not in up:
            up[e["node"]] = e["t_common_s"]
        if e["kind"] == "landed":
            down[e["node"]] = e["t_common_s"]
    t_end = max((e["t_common_s"] for e in events), default=0.0)
    # longest no-path stretch per drone, inside its airborne window
    longest, worst = 0.0, None
    run = {}                                  # drone -> start of the current no-path stretch
    last_t = {}
    with open(os.path.join(run_dir, "connectivity.csv")) as f:
        for r in csv.DictReader(f):
            n, t = r["drone"], float(r["t_common_s"])
            if n not in up or t < up[n] or t > down.get(n, t_end):
                run.pop(n, None)
                continue
            if r["path_to_gcs"] == "1":
                if n in run:
                    d = last_t[n] - run.pop(n)
                    if d > longest:
                        longest, worst = d, n
            else:
                run.setdefault(n, t)
                last_t[n] = t
    for n, t0 in run.items():                 # still without a path at the end
        d = last_t[n] - t0
        if d > longest:
            longest, worst = d, n
    freezes = []
    for n, v in (s.get("landed") or {}).items():
        if v.get("armed") or v.get("z", 0.0) > 1.0:
            freezes.append(f"{n} did not land (z {v.get('z')})")
    # T6j round 2: two ways a hold ends that the mission does not log as "safety_hold_end"
    # (round 1 counted them as freezes in 11 of 12 lanes, all false):
    #   * a "before_takeoff" hold (take-off column not clear yet) ends at that drone's
    #     "takeoff" event (mission/agents/flight.py run(): it logs only the start);
    #   * a hold on the trip home ends when the drone gives way ("give_way", D34 b: it stops
    #     holding and goes back down).
    # Both still count as a freeze if they lasted more than FREEZE_HOLD_S.
    open_holds = {}

    def close(n, t, how):
        t0 = open_holds.pop(n, None)
        if t0 is not None and t - t0 > FREEZE_HOLD_S:
            freezes.append(f"{n} held {t - t0:.1f} s (until {how})")

    for e in events:
        if e["kind"] == "safety_hold":
            open_holds[e["node"]] = e["t_common_s"]
        elif e["kind"] == "safety_hold_end":
            if e.get("held_s", 0.0) > FREEZE_HOLD_S:
                freezes.append(f"{e['node']} held {e['held_s']} s")
            open_holds.pop(e["node"], None)
        elif e["kind"] in ("takeoff", "give_way") and e.get("node") in open_holds:
            close(e["node"], e["t_common_s"], e["kind"])
    for n, t0 in open_holds.items():
        if t_end - t0 > FREEZE_HOLD_S:
            freezes.append(f"{n} still holding after {t_end - t0:.0f} s")
    out = {
        "end": s.get("end"),
        "end_reason": s.get("end_reason"),
        "longest_no_path_s": round(longest, 1),
        "longest_no_path_drone": worst,
        "freezes": freezes,
        "give_ways": sum((s.get("give_ways") or {}).values()),
        "safety_holds": sum((s.get("safety_holds") or {}).values()),
        "disturbance": [{k: e.get(k) for k in ("kind", "t_common_s", "name", "value", "node", "seconds")}
                        for e in events if e["kind"] in ("lab_radio_set", "lab_stall")],
        "landing_duration_s": s.get("landing_duration_s"),
        "real_time_factor": s.get("real_time_factor"),
    }
    with open(os.path.join(run_dir, "lab_check.json"), "w") as f:
        json.dump(out, f, indent=1)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
