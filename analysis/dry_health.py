#!/usr/bin/env python3
"""
dry_health.py - T9-82: was a DRY run's computer fast enough for its result to count?

A dry run (fake autopilot) runs all 24 drones, the GCS and the radio model in ONE Python
process, on a fake clock running `speedup` times faster than the wall clock. If the machine is
too busy (b001-b003: 25 full-size dry runs at once at speed 1.5), the radio model cannot do
its work in time: heartbeats arrive late, every drone's picture of its neighbours is old, and
relays briefly believe a neighbour is lost (D50 acts on 1 s of silence) and re-space. That is
an artefact of the test machine, not a property of the mission, so such a run is INVALID: it
counts neither as a pass nor as a failure, and is run again on a less busy machine.

Measured after the run, from its own logs only (no ground truth involved):
  * table age: tables.csv gives, every logging period, how old each drone's newest heartbeat
    from every other drone is. Drones send 5 heartbeats a second, so in a healthy run the
    median age between two airborne drones is about 0.2 s (smoke runs of 27 Nov: 0.21-0.22 s;
    b001: 1.2-2.9 s). Limit: `max_median_age_s` (0.6 s).
  * radio ticks: events.jsonl "loop_rate" rows give the radio model's ticks per sim second
    (it aims at 20). Limit: the median over the run must reach `min_ticks_share` (0.9) of that.

    python3 -m analysis.dry_health runs/<run folder>          # prints the verdict as JSON
"""

import csv
import json
import os
import statistics
import sys

MAX_MEDIAN_AGE_S = 0.6
MIN_TICKS_SHARE = 0.9
TICKS_AIM = 20.0


def table_ages(run_dir, after_s=None, max_rows=400000):
    """Ages (s) of drone-to-drone table entries (the GCS as observer is left out), from
    after_s on (default: from the first row whose observer is not the GCS)."""
    ages = []
    # (tables.csv may be tables.csv.gz: finished dry runs are compressed, see dry_batch.compress_run)
    from mission.logs import open_table
    try:
        f = open_table(run_dir, "tables")
    except FileNotFoundError:
        return ages
    with f:
        for row in csv.DictReader(f):
            if row["observer"] == "GCS" or row["subject"] == "GCS":
                continue
            try:
                t, age = float(row["t_common_s"]), float(row["age_s"])
            except (TypeError, ValueError):
                continue
            if after_s is not None and t < after_s:
                continue
            ages.append(age)
            if len(ages) >= max_rows:
                break
    return ages


def radio_ticks(run_dir):
    """Radio ticks per sim second from every loop_rate event."""
    out = []
    path = os.path.join(run_dir, "events.jsonl")
    if not os.path.exists(path):
        return out
    with open(path) as f:
        for line in f:
            if '"loop_rate"' not in line:
                continue
            try:
                e = json.loads(line)
            except ValueError:
                continue
            v = e.get("radio_ticks_per_sim_s")
            if v is not None:
                out.append(float(v))
    return out


def judge(ages, ticks, max_median_age_s=MAX_MEDIAN_AGE_S, min_ticks_share=MIN_TICKS_SHARE,
          ticks_aim=TICKS_AIM):
    """The verdict from the two measurements: {"valid": bool, "why": [...], ...}."""
    why = []
    med_age = round(statistics.median(ages), 3) if ages else None
    med_ticks = round(statistics.median(ticks), 2) if ticks else None
    if med_age is not None and med_age > max_median_age_s:
        why.append(f"heartbeats {med_age} s old (median; limit {max_median_age_s} s)")
    if med_ticks is not None and med_ticks < min_ticks_share * ticks_aim:
        why.append(f"radio {med_ticks} ticks per sim s (median; aim {ticks_aim})")
    return {"valid": not why, "why": why, "median_table_age_s": med_age,
            "median_radio_ticks_per_sim_s": med_ticks, "table_rows": len(ages)}


def health(run_dir):
    return judge(table_ages(run_dir), radio_ticks(run_dir))


if __name__ == "__main__":
    print(json.dumps(health(sys.argv[1]), indent=1))
