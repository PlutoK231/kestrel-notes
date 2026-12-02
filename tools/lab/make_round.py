#!/usr/bin/env python3
"""
make_round.py - turn tools/lab/next_round.yaml (written by the Developer each round, T6j) into
a queue file for the lab lanes (tools/batch/run_queue.py --lanes N).

next_round.yaml:
    round: 3
    note: why these settings
    lanes:                          # one entry per lane (lane 1, 2, ...)
      - {turn: south, seed: 301}                                    # clean
      - {turn: north, seed: 302, disturbance: {ber: 1.0e-4}}        # radio bit errors from RECALL
      - {turn: south, seed: 303, disturbance: {loss: 0.1}}          # extra packet loss from RECALL
      - {turn: north, seed: 304, disturbance: {stall: {drone: lab_iris_gimbal_nocam_11, seconds: 8}}}
      - {turn: south, seed: 305, overrides: {mission.recall_gap_s: 20}, fix: B}   # fix B on this lane
or a single line  STOP: <reason>  (then the loop ends).

Prints the queue file's path (or STOP: ...). The labels are r<round>_l<lane>.
"""
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))


def disturbance_overrides(d):
    """The --set overrides of one lane's disturbance (recall_lab section of mission.yaml)."""
    if not d:
        return {}
    out = {}
    sched = []
    if "ber" in d:
        sched.append([float(d.get("at_s", 0)), "ber", float(d["ber"])])
    if "loss" in d:
        sched.append([float(d.get("at_s", 0)), "extra_loss", float(d["loss"])])
    if sched:
        out["recall_lab.lab_radio_schedule"] = sched
    if "stall" in d:
        st = d["stall"]
        out["recall_lab.lab_stall"] = {"drone": st["drone"], "seconds": float(st.get("seconds", 8)),
                                       "at_m": float(st.get("at_m", 5))}
    return out


def main():
    lab = yaml.safe_load(open(os.path.join(HERE, "lab.yaml")))
    with open(os.path.join(HERE, "next_round.yaml")) as f:
        text = f.read()
    if text.lstrip().startswith("STOP"):
        print(text.strip().splitlines()[0])
        return 0
    nr = yaml.safe_load(text)
    rnd = int(nr["round"])
    runs = []
    for k, ln in enumerate(nr["lanes"], start=1):
        ov = {"recall_lab.lab_turn": ln.get("turn", "south"),
              "mission.run_tag": f"T6j_r{rnd:02d}_l{k}"}
        ov.update(disturbance_overrides(ln.get("disturbance")))
        ov.update(ln.get("overrides") or {})
        runs.append({"label": f"r{rnd:02d}_l{k}", "lane": k, "scenario": "mission/scenarios/recall_lab.yaml",
                     "seed": int(ln.get("seed", 100 * rnd + k)), "profile": "recall_lab", "overrides": ov,
                     "disturbance": bool(ln.get("disturbance")), "fix": ln.get("fix"),
                     "expected_min": lab["expected_min"], "max_min": lab["max_min"]})
    q = os.path.join(os.path.expanduser("~/uavx-batch"), "lanes", f"lab_round_{rnd:02d}.yaml")
    os.makedirs(os.path.dirname(q), exist_ok=True)
    with open(q, "w") as f:
        yaml.safe_dump({"batch": lab["batch"], "runs": runs}, f, sort_keys=False)
    print(q)
    return 0


if __name__ == "__main__":
    sys.exit(main())
