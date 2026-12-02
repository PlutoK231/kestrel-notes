"""Tally the GCS schedule shifts of every run in a dry batch (T9 loop diagnostics, after a run only).

The GCS shifts the swap plan twice: once early in the launch phase (an estimate of when START will
be) and once at START (the real value). If the two differ, the handovers whose spare was already
sent before START fly off the plan by that difference (T9-85).

Usage: python3 tools/t9loop/shift_tally.py <batch name> [<batch name> ...]
"""
import glob
import json
import os
import sys


def shifts(run_dir):
    out = []
    for line in open(os.path.join(run_dir, "events.jsonl")):
        if '"schedule_shift"' in line or '"run_start"' in line:
            e = json.loads(line)
            if e["kind"] == "schedule_shift":
                out.append((round(e["t_common_s"]), e["shift_s"], e.get("from_start")))
    return out


def main(names):
    for name in names:
        for rd in sorted(glob.glob(f"runs/t9_batches/{name}/*/run_dir.txt")):
            label = rd.split("/")[-2]
            run_dir = open(rd).read().strip()
            if os.path.exists(os.path.join(run_dir, "events.jsonl")):
                print(name, label, shifts(run_dir))


if __name__ == "__main__":
    main(sys.argv[1:])
