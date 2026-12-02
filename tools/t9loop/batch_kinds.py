"""T9 diagnosis (after runs only): print chosen event kinds for every run of a dry batch.

Usage: python3 tools/t9loop/batch_kinds.py runs/t9_batches/<batch> <t_from> <kind,kind,...> [t_to] [max per run]
Each run's folder is read from <label>/run_dir.txt. Reads only events.jsonl.
"""
import json
import os
import sys


def main():
    batch, t0, want = sys.argv[1], float(sys.argv[2]), set(sys.argv[3].split(","))
    t1 = float(sys.argv[4]) if len(sys.argv) > 4 else 1e12
    nmax = int(sys.argv[5]) if len(sys.argv) > 5 else 40
    for label in sorted(os.listdir(batch)):
        rd = os.path.join(batch, label, "run_dir.txt")
        if not os.path.isfile(rd):
            continue
        run = open(rd).read().strip()
        print("==", label)
        n = 0
        try:
            lines = open(os.path.join(run, "events.jsonl"))
        except OSError as exc:
            print("   (no events:", exc, ")")
            continue
        for line in lines:
            try:
                e = json.loads(line)
            except ValueError:
                continue
            t = e.get("t_common_s", 0.0)
            if t < t0 or t > t1 or e.get("kind") not in want:
                continue
            n += 1
            if n > nmax:
                continue
            d = dict((a, b) for a, b in e.items() if a not in ("gps_time_s", "gps_source", "t_common_s", "kind"))
            print("  ", round(t, 1), e["kind"], json.dumps(d)[:420].replace("ardupilot_iris_gimbal_", "#"))
        if n > nmax:
            print("   ...", n - nmax, "more")


if __name__ == "__main__":
    main()
