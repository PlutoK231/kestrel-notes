"""T9 diagnosis (after a run only): what the fleet does after the mission end / recall.

Usage: python3 analysis/t9_after_recall.py <run folder> [t_from] [t_to] [max_lines]
Prints: event kinds counted after t_from, each drone's last state, and the first events in
[t_from, t_to] (skipping the high-rate housekeeping kinds). Reads only events.jsonl.
"""
import collections
import json
import sys

SKIP = {"loop_rate", "table", "radio_tick", "link", "pose", "telemetry"}


def main():
    run = sys.argv[1]
    t0 = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    t1 = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
    nmax = int(sys.argv[4]) if len(sys.argv) > 4 else 80
    kinds, last, rows = collections.Counter(), {}, []
    for line in open(run + "/events.jsonl"):
        try:
            e = json.loads(line)
        except ValueError:
            continue
        t = e.get("t_common_s", 0.0)
        k, n = e.get("kind"), str(e.get("node", ""))
        if t > t0:
            kinds[k] += 1
        if "state" in str(k):
            last[n] = (round(t, 1), e.get("to") or e.get("state") or e.get("new"))
        if t0 < t < t1 and k not in SKIP:
            rest = {a: b for a, b in e.items() if a not in ("t_common_s", "node", "kind")}
            rows.append((round(t, 1), n[-3:], k, rest))
    print("kinds after", t0, kinds.most_common(30))
    for n, v in sorted(last.items()):
        print("last state", n[-3:], v)
    for r in rows[:nmax]:
        print(str(r)[:260])


if __name__ == "__main__":
    main()
