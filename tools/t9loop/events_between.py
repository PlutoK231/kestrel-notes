"""Events of a finished run between two sim times (T9 loop helper).

Usage: python3 tools/t9loop/events_between.py <run_dir> t_from t_to [word]

Prints one line per event (loop_rate skipped); with `word`, only events whose text contains it.
Reads events.jsonl after the run only.
"""
import json
import sys

rd, a, b = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
word = sys.argv[4] if len(sys.argv) > 4 else None
skip = ("gps_time_s", "gps_source", "t_common_s")
for line in open(rd + "/events.jsonl"):
    try:
        e = json.loads(line)
    except ValueError:
        continue
    t = e.get("t_common_s") or 0
    if a <= t <= b and e.get("kind") != "loop_rate":
        s = json.dumps({k: v for k, v in e.items() if k not in skip})
        if word is None or word in s:
            print("%.1f %s" % (t, s[:300]))
