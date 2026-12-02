#!/usr/bin/env python3
"""
team_log_check.py - validate every record of a run's team_log/mission.jsonl against the
organisers' uavsim/docs/LOGGING.md (task T7r2, D48 i). After a run only.

    python3 -m analysis.team_log_check runs/<run folder>     (prints a summary; exit 1 on errors)
"""

import json
import os
import sys

REQUIRED = {
    "mission": {"event": str, "note": str},
    # T11 item 6 (LOGGING.md of 23-24 Nov): marker_id, the marker image, the vehicles (relay order)
    "report": {"marker_id": int, "image": str, "vehicles": list, "position": dict, "confidence": (int, float)},
    "detection": {"vehicle": str, "marker_id": int, "position": dict, "confidence": (int, float),
                  "vehicle_pose": dict},
    "state": {"vehicle": str, "state": str, "task": str},
    "command": {"vehicle": str, "msg": str, "fields": dict},
    "comms": {"from": str, "to": (str, list), "type": str, "summary": (dict, str)},
}
MISSION_EVENTS = ("start", "end", "abort")


def check_position(p):
    if "enu" in p:
        v = p["enu"]
    elif "geo" in p:
        v = p["geo"]
    else:
        return "position needs 'enu' or 'geo'"
    if not (isinstance(v, list) and len(v) == 3 and all(isinstance(c, (int, float)) for c in v)):
        return "position must be a list of 3 numbers"
    return None


def check_record(r):
    """A list of problems with one record (empty = valid)."""
    out = []
    kind = r.get("kind")
    if kind not in REQUIRED:
        return [f"unknown kind {kind!r}"]
    if not isinstance(r.get("sim_time"), (int, float)):
        out.append("sim_time missing or not a number")
    for key, typ in REQUIRED[kind].items():
        if key not in r:
            out.append(f"{kind}: '{key}' missing")
        elif not isinstance(r[key], typ) or isinstance(r[key], bool):
            out.append(f"{kind}: '{key}' has the wrong type ({type(r[key]).__name__})")
    if kind == "report" and isinstance(r.get("vehicles"), list) and not r["vehicles"]:
        out.append("report: 'vehicles' is empty (the finder, then the relays in order)")
    if kind == "mission" and r.get("event") not in MISSION_EVENTS:
        out.append(f"mission: event {r.get('event')!r} not in {MISSION_EVENTS}")
    for key in ("position", "vehicle_pose"):
        if isinstance(r.get(key), dict):
            bad = check_position(r[key])
            if bad:
                out.append(f"{kind}: {key}: {bad}")
    return out


def check_file(path):
    """(counts per kind, [(line number, problem)])"""
    counts, problems = {}, []
    with open(path) as f:
        for i, line in enumerate(f, 1):
            try:
                r = json.loads(line)
            except ValueError:
                problems.append((i, "not valid JSON"))
                continue
            counts[r.get("kind")] = counts.get(r.get("kind"), 0) + 1
            for p in check_record(r):
                problems.append((i, p))
    for kind in ("mission", "report", "comms"):     # T11: comms are required now (LOGGING.md)
        if kind == "report":
            continue                       # a run without cameras has no reports
        if not counts.get(kind):
            problems.append((0, f"no '{kind}' record (required)"))
    return counts, problems


def main(run_dir):
    path = os.path.join(run_dir, "team_log", "mission.jsonl")
    counts, problems = check_file(path)
    print(json.dumps({"file": path, "records": counts, "problems": len(problems)}, indent=1))
    for i, p in problems[:30]:
        print(f"  line {i}: {p}")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
