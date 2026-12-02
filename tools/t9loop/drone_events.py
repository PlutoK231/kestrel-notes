"""Print one drone's events in a run folder between two sim times (debug helper, after a run only).

Usage: python3 tools/t9loop/drone_events.py <run_dir> <drone number> [t_from] [t_to]
Skips the noisy kinds (loop_rate, heartbeat). Long events are cut to 300 characters.
"""
import json
import sys

run, num = sys.argv[1], sys.argv[2]
t_from = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
t_to = float(sys.argv[4]) if len(sys.argv) > 4 else 1e9
name = "ardupilot_iris_gimbal_" + num
skip = {"loop_rate", "heartbeat"}
drop = ("t_common_s", "gps_time_s", "gps_source", "kind")
for line in open(run.rstrip("/") + "/events.jsonl"):
    e = json.loads(line)
    t = e.get("t_common_s") or 0.0
    if t < t_from or t > t_to or e.get("kind") in skip:
        continue
    if e.get("node") != name and name not in json.dumps(e)[:400]:
        continue
    rest = {k: v for k, v in e.items() if k not in drop}
    print(round(t, 1), e.get("kind"), json.dumps(rest)[:300])
