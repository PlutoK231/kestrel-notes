#!/usr/bin/env python3
"""
t9_live_replay.py - D69 (T9 Review 13): what would the live planner (PACE + HOLD) have decided in a
FINISHED dry run? The GCS's view is rebuilt from the run's own logs after the run (every drone's
telemetry as a heartbeat, job sends, re-times and handovers from events.jsonl), and the planner's
cycle runs once a second over [t_from, t_to]. Prints its PACE and HOLD decisions and cycle times.
The drones in the log did not obey them, so only the first decisions are meaningful.

    bash tools/t9loop/py.sh analysis/t9_live_replay.py <batch> <run label> <t_from> <t_to>
    e.g. analysis/t9_live_replay.py b024 s10 900 975
"""
import csv, json, sys, glob
sys.path.insert(0, ".")
import yaml
from analysis.t9_live_lag import run_cfg
from mission.agents.base import NeighbourTable
from mission.live_plan import LivePlanner, Reference
from mission.swap_plan import rename_schedule

class Log:
    def __init__(s): s.ev = []
    def event(s, t, kind, **k): s.ev.append((t, kind, k))

batch, seed, t_a, t_b = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
d = glob.glob(f"runs/mpstme_skyquest_T9_dry_{seed}_{batch}_{seed}_*")[0]
cfg, params = run_cfg(yaml.safe_load(open(f"tools/t9loop/batches/{batch}.yaml")))
cfg["swaps"]["live"]["holds"] = True
if len(sys.argv) > 5:
    cfg["swaps"]["live"]["hold_extra_m"] = float(sys.argv[5])    # (optional: try another conflict distance)
from mission.swap_plan import schedule_margin                    # (as the run does, T9-83)
_m = schedule_margin(cfg["swaps"]["schedule_file"], json.load(open(cfg["swaps"]["schedule_file"])))
if _m is not None:
    cfg["swaps"]["sep_margin_m"] = _m
man = json.load(open(d + "/manifest.json"))
data, _ = rename_schedule(json.load(open(cfg["swaps"]["schedule_file"])), man)
ref = Reference(data, cfg, params, man)
ev = [json.loads(x) for x in open(d + "/events.jsonl")]
sh = [e["shift_s"] for e in ev if e["kind"] == "schedule_shift" and e.get("from_start")][-1]
jobs = {j["num"]: dict(j, status="planned", retime=0.0) for j in data["jobs"]}
evi = 0
rows = {}
for r in csv.DictReader(open(d + "/telemetry.csv")):
    t = float(r["t_common_s"])
    if t_a - 5 <= t <= t_b:
        rows.setdefault(round(t * 2) / 2, []).append(r)
log = Log()
lp = LivePlanner(ref, cfg, params, log)
table = NeighbourTable(stale_after_s=3.0)
states = {}
seq = 0
evs = sorted(ev, key=lambda e: e["t_common_s"])
for tt in sorted(rows):
    for r in rows[tt]:
        seq += 1
        states[r["drone"]] = r["state"]
        table.update(r["drone"], {"seq": seq, "pos": (float(r["x"]), float(r["y"]), float(r["z"])),
                                  "vel": (float(r["vx"]), float(r["vy"]), float(r["vz"])), "clock": float(r["t_common_s"]),
                                  "role": r["role"], "slot": 0, "state": r["state"]}, float(r["t_common_s"]))
    while evi < len(evs) and evs[evi]["t_common_s"] <= tt:
        e = evs[evi]; evi += 1
        if e["kind"] == "job_sent": jobs[e["num"]]["status"] = "sent"
        elif e["kind"] == "job_retime": jobs[e["num"]]["retime"] = float(e["retime_s"])
        elif e["kind"] == "handover":
            jobs[e["num"]]["status"] = "handed"; jobs[e["num"]]["handover"] = {"frm": e["frm"]}
    if tt < t_a or abs(tt - round(tt)) > 1e-6:
        continue
    lp.cycle(tt, sh, list(jobs.values()), table, lambda n: states.get(n), {}, {})
for t, k, kw in log.ev:
    if k in ("live_hold", "live_pace"):
        print(round(t, 1), k, {a: b for a, b in kw.items() if a != "node"})
print("stats", {k: v for k, v in lp.stats.items() if k in ("cycles", "holds", "hold_s", "cycle_ms_max")},
      "mean ms", round(lp.stats["cycle_ms_sum"] / max(1, lp.stats["cycles"]), 1))
