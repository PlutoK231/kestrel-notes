"""T9 diagnosis (after a run only): which event kinds a run logged after a given time.

Usage: python3 tools/t9loop/kinds_after.py <run folder> <t_from> [kind,kind,...] [t_to]
Without kinds: one line per event kind - count, first time, last time (housekeeping kinds skipped).
With kinds: prints those events (drone names shortened to #<num>). Reads only events.jsonl.
"""
import collections
import json
import sys

SKIP = {"loop_rate", "table", "roster", "governor_leash"}


def main():
    run, t0 = sys.argv[1], float(sys.argv[2])
    want = set(sys.argv[3].split(",")) if len(sys.argv) > 3 and sys.argv[3] else set()
    t1 = float(sys.argv[4]) if len(sys.argv) > 4 else 1e12
    seen = collections.OrderedDict()
    for line in open(run + "/events.jsonl"):
        try:
            e = json.loads(line)
        except ValueError:
            continue
        t = e.get("t_common_s", 0.0)
        k = e.get("kind")
        if t < t0 or t > t1 or k in SKIP:
            continue
        if k in want:
            d = dict((a, b) for a, b in e.items()
                     if a not in ("gps_time_s", "gps_source", "t_common_s", "kind"))
            print(round(t, 1), k, json.dumps(d)[:340].replace("ardupilot_iris_gimbal_", "#"))
        v = seen.setdefault(k, [0, t, t])
        v[0] += 1
        v[2] = t
    if not want:
        for k, v in seen.items():
            print(k, v[0], round(v[1], 1), round(v[2], 1))


if __name__ == "__main__":
    main()
