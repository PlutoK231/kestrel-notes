"""T9 diagnosis (after a run only): every separation / geofence breach a run's monitor logged,
for runs without a summary.json (stopped by hand) where t9_check cannot run.

Usage: python analysis/t9_breach_list.py <run folder> [<run folder> ...]
Prints one line per breach episode (kind, drones, closest value, first time).
"""
import json
import sys


def main():
    for run in sys.argv[1:]:
        eps = {}
        for line in open(run + "/events.jsonl"):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            if e.get("kind") != "SAFETY_BREACH":
                continue
            for b in e.get("breaches") or []:
                key = tuple(sorted(str(v)[-2:].strip("_") for v in b[1:3])) if b[0] == "separation" \
                    else (str(b[1])[-2:].strip("_"),)
                val = b[3] if b[0] == "separation" and len(b) > 3 else None
                k = (b[0],) + key
                t = round(e.get("t_common_s", 0.0), 1)
                old = eps.get(k)
                if old is None:
                    eps[k] = [t, val]
                elif val is not None and (old[1] is None or val < old[1]):
                    old[1] = val
        print(run.split("/")[-1][-36:], "breaches:", len(eps))
        for k, (t, v) in sorted(eps.items(), key=lambda kv: kv[1][0]):
            print("   ", k, "first", t, "closest", v)


if __name__ == "__main__":
    main()
