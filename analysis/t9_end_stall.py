"""T9 diagnosis (after a run only): why a dry batch's runs did not finish after the mission end.

Usage: python3 analysis/t9_end_stall.py runs/t9_batches/<batch>
For each run of the batch (folder named in <label>/run_dir.txt) prints: the mission end time and
reason, every GCS drone_lost (who, role, last state, where), the GCS commands sent after the mission
end (RECALL, GO_HOME, ...), and the drones still waiting for GO HOME at the end (agent_failed with
"waiting for GO HOME"). Reads only events.jsonl.
"""
import collections
import json
import os
import sys


def one(run):
    end, lost, cmds, stuck = None, [], collections.Counter(), []
    holds, last_t = {}, 0.0                     # drone -> its open safety hold; last event time
    for line in open(os.path.join(run, "events.jsonl")):
        try:
            e = json.loads(line)
        except ValueError:
            continue
        t, k = e.get("t_common_s", 0.0), e.get("kind")
        if k == "mission_end":
            end = (round(t, 1), e.get("reason"))
        elif k == "drone_lost":
            lost.append((round(t, 1), e.get("drone", "")[-2:].strip("_"), e.get("role"),
                         e.get("last_state"), [round(v) for v in e.get("last_xyz", [])[:2]]))
        elif k == "command_sent" and end is not None:
            cmds[e.get("cmd")] += 1
        elif k == "agent_failed" and "GO HOME" in str(e.get("error")):
            stuck.append(str(e.get("node", ""))[-2:].strip("_"))
        n = str(e.get("node", ""))[-2:].strip("_")
        if k == "safety_hold":
            holds.setdefault(n, (round(t, 1), str(e.get("other", ""))[-2:].strip("_"), e.get("state"),
                                 e.get("distance_m")))
        elif k == "safety_hold_end":
            holds.pop(n, None)
        last_t = max(last_t, t)
    # a hold that never ended and began > 300 s before the run's last event = a deadlock
    open_holds = {n: h for n, h in holds.items() if last_t - h[0] > 300}
    return end, lost, dict(cmds), stuck, open_holds


def main():
    batch = sys.argv[1]
    for lab in sorted(os.listdir(batch)):
        f = os.path.join(batch, lab, "run_dir.txt")
        if not os.path.exists(f):
            continue
        end, lost, cmds, stuck, open_holds = one(open(f).read().strip())
        print("==", lab, "end", end, "cmds after end", cmds)
        for x in lost:
            print("   lost", x)
        print("   still waiting for GO HOME at the limit:", len(stuck), sorted(stuck))
        for n, h in sorted(open_holds.items(), key=lambda kv: kv[1][0]):
            print("   open safety hold: drone", n, "since", h[0], "for", h[1], "state", h[2], "dist", h[3])


if __name__ == "__main__":
    main()
