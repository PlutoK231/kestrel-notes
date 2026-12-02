"""Tally the run-time waits that move a run off its plan, for every run of a dry batch (T9-83).

For each run of runs/t9_batches/<batch>/ prints the breach (if any), and every approach wait
(a tired drone hovering over its pad before landing) and take-off wait longer than a few seconds.

Usage: python3 tools/t9loop/batch_waits.py <batch name> [min wait s, default 5]
"""
import glob
import json
import os
import sys


def main(batch, min_s=5.0):
    for rd in sorted(glob.glob(f"runs/t9_batches/{batch}/*/run_dir.txt")):
        label = os.path.basename(os.path.dirname(rd))
        run = open(rd).read().strip()
        ev = [json.loads(line) for line in open(os.path.join(run, "events.jsonl"))]
        breach = [e["breaches"] for e in ev if e["kind"] == "SAFETY_BREACH"]
        print(f"== {label}: breach {breach[0] if breach else None}")
        for kind in ("approach_wait_end", "takeoff_wait_end"):
            w = [(round(e["t_common_s"]), e["node"][-2:], e["waited_s"]) for e in ev
                 if e["kind"] == kind and e["waited_s"] > min_s]
            print(f"   {kind}: {w}")


if __name__ == "__main__":
    main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 5.0)
