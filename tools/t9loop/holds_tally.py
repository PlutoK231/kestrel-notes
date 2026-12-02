"""Safety holds of every run of a dry batch in a time window (T9 loop helper).

Usage: python3 tools/t9loop/holds_tally.py <batch> t_from t_to [drone_suffix]

Per run: each safety_hold (who, against whom, distance, limit, speed) and how long it lasted.
Reads the runs' events.jsonl after the runs only.
"""
import json
import os
import sys

batch, a, b = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
who = sys.argv[4] if len(sys.argv) > 4 else None
root = os.path.join("runs", "t9_batches", batch)
for label in sorted(os.listdir(root), key=lambda s: (len(s), s)):
    rdf = os.path.join(root, label, "run_dir.txt")
    if not os.path.isfile(rdf):
        continue
    ev = os.path.join(open(rdf).read().strip(), "events.jsonl")
    lines = []
    total = 0.0
    for line in open(ev):
        try:
            e = json.loads(line)
        except ValueError:
            continue
        t = e.get("t_common_s") or 0
        if not (a <= t <= b) or e.get("kind") not in ("safety_hold", "safety_hold_end"):
            continue
        n = e.get("node", "").rsplit("_", 1)[-1]
        if who is not None and n != who:
            continue
        if e["kind"] == "safety_hold":
            lines.append("  %.1f %s vs %s d %.1f lim %.1f v %.1f %s" % (
                t, n, e.get("other", "").rsplit("_", 1)[-1], e.get("distance_m", 0), e.get("limit_m", 0),
                e.get("speed_mps", 0), e.get("state")))
        else:
            total += e.get("held_s", 0)
            lines.append("  %.1f %s end held %.1f s" % (t, n, e.get("held_s", 0)))
    print("== %s  (held %.1f s in window)" % (label, total))
    print("\n".join(lines[:8]))
