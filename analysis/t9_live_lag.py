#!/usr/bin/env python3
"""
t9_live_lag.py - D67 (T9 Review 12 item 5): how late the drones in transit were against the designed
plan, per batch, AFTER the runs (reads each run's telemetry and events; never during a run).

For every job: the spare from its JOB until its handover, the tired drone from its handover until it
landed, sampled every --every s in the transit states: its LAG = the plan's now minus the planned
time of the point of its planned track where it is (mission/live_plan.py's own matching, the plan
rebuilt as verify() builds it). Works for runs without the live planner too (b023 = "before").
Also counts the live planner's own events: PACE on/off, refusals by reason, PACEs the drones heard.

    bash tools/t9loop/py.sh analysis/t9_live_lag.py <batch name> [<batch name> ...] [--every 5]

Prints a table per batch and phase (out / home / pad: median, p90, worst lag in s), writes
runs/t9_batches/<batch>/live_lag.json.
"""
import argparse
import csv
import glob
import json
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, ".")
from mission.live_plan import LivePlanner, Reference          # noqa: E402

PHASE = {"taking_off": "out", "outbound": "out", "job_out": "out",
         "relieved": "home", "leaving": "home", "riding_home": "home", "home_corridor": "home",
         "to_pad": "pad", "pad_approach": "pad", "landing": "pad", "descending": "pad"}


class _Log:
    def event(self, *a, **k):
        pass


def run_cfg(batch):
    from mission.run import apply_overrides
    from mission.settings import load_config, load_params
    from mission.swaps import apply_inflight_layers
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    apply_overrides(cfg, list(batch.get("set") or []))
    apply_inflight_layers(cfg)
    return cfg, load_params(cfg["params_file"])


def runs_of(name):
    return sorted(d for d in glob.glob(f"runs/mpstme_skyquest_T9_dry_*_{name}_s*_*") if os.path.isdir(d))


def one_run(d, cfg, params, every):
    ev = [json.loads(x) for x in open(os.path.join(d, "events.jsonl"))]
    from mission.swap_plan import rename_schedule
    man = json.load(open(os.path.join(d, "manifest.json")))
    data, _m = rename_schedule(json.load(open(cfg["swaps"]["schedule_file"])), man)   # (the plan the run flew)
    ref = Reference(data, cfg, params, man)
    sh = 0.0
    t_end = min([e["t_common_s"] for e in ev if e.get("kind") == "mission_end"] or [1e12])
    retime, sent, handed, landed = {}, {}, {}, {}
    live = {"pace_on": 0, "pace_off": 0, "refused": {}, "pace_received": 0, "cycle_ms": []}
    for e in ev:
        k, t = e.get("kind"), e.get("t_common_s")
        if k == "schedule_shift" and e.get("from_start"):
            sh = float(e["shift_s"])
        elif k == "job_retime":
            retime[e["num"]] = float(e["retime_s"])
        elif k == "job_sent":
            sent[e["num"]] = (e["spare"], t)
        elif k == "handover":
            handed[e["num"]] = (e["frm"], t)
        elif k == "landed":
            landed.setdefault(e["node"], []).append(t)
        elif k == "live_pace":
            live["pace_on" if e.get("on") else "pace_off"] += 1
        elif k == "live_refused":
            w = (e.get("why") or ["?"])[0].split(" ")[0]
            live["refused"][w] = live["refused"].get(w, 0) + 1
        elif k == "pace_received":
            live["pace_received"] += 1
        elif k == "live_lag":
            live["cycle_ms"].append(float(e.get("ms", 0.0)))
    # telemetry: per drone, sampled every `every` s
    tel = {}
    last = {}
    with open(os.path.join(d, "telemetry.csv")) as f:
        for r in csv.DictReader(f):
            n, t = r["drone"], float(r["t_common_s"])
            if r["state"] not in PHASE or t - last.get(n, -1e9) < every:
                continue
            last[n] = t
            tel.setdefault(n, []).append((t, r["state"], float(r["x"]), float(r["y"]), float(r["z"])))
    jobs = {j["num"]: j for j in data["jobs"]}
    lags = []
    for num, j in jobs.items():
        for role, (who, t_a), t_b in (("spare", sent.get(num, (None, None)), (handed.get(num) or (None, None))[1]),
                                      ("tired", handed.get(num, (None, None)), None)):
            if who is None or t_a is None:
                continue
            if t_b is None:
                t_b = min([x for x in landed.get(who, []) if x > t_a] or [1e9])
            lp = LivePlanner(ref, cfg, params, _Log())
            jj = dict(j, retime=retime.get(num, 0.0))
            for t, st, x, y, z in tel.get(who, []):
                if not (t_a <= t <= t_b) or t > t_end:       # (in the mission only: D63's end has its own rules)
                    continue
                tau = t - sh - jj["retime"]
                s, dist = lp.match(who, jj, role, (x, y, z), tau)
                if s is not None:
                    lags.append((PHASE[st], tau - s, num, role, st, round(t, 1)))
    return lags, live


def stats(xs):
    if not xs:
        return {"n": 0}
    a = np.asarray(xs)
    return {"n": len(a), "median": round(float(np.median(a)), 1), "p90": round(float(np.percentile(a, 90)), 1),
            "worst": round(float(a.max()), 1), "late_5s_share": round(float((a >= 5.0).mean()), 2)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--every", type=float, default=5.0)
    a = ap.parse_args()
    for name in a.batches:
        batch = yaml.safe_load(open(f"tools/t9loop/batches/{name}.yaml"))
        cfg, params = run_cfg(batch)
        allx, lv = [], {"pace_on": 0, "pace_off": 0, "refused": {}, "pace_received": 0, "cycle_ms": []}
        per_run = {}
        for d in runs_of(name):
            try:
                lags, live = one_run(d, cfg, params, a.every)
            except Exception as ex:                       # (a run that broke early: say so, go on)
                print(f"{os.path.basename(d)}: skipped ({ex})")
                continue
            allx += lags
            per_run[os.path.basename(d)] = stats([x[1] for x in lags])
            for k in ("pace_on", "pace_off", "pace_received"):
                lv[k] += live[k]
            for k, v in live["refused"].items():
                lv["refused"][k] = lv["refused"].get(k, 0) + v
            lv["cycle_ms"] += live["cycle_ms"]
        out = {"batch": name, "runs": len(per_run), "every_s": a.every,
               "all": stats([x[1] for x in allx]),
               "phases": {p: stats([x[1] for x in allx if x[0] == p]) for p in ("out", "home", "pad")},
               "live": {k: v for k, v in lv.items() if k != "cycle_ms"},
               "cycle_ms": stats(lv["cycle_ms"]), "per_run": per_run}
        print(f"== {name}: {out['runs']} runs; lag (s) all {out['all']}")
        for p, s in out["phases"].items():
            print(f"   {p:5s} {s}")
        print(f"   live planner: {out['live']}  cycle ms {out['cycle_ms']}")
        os.makedirs(f"runs/t9_batches/{name}", exist_ok=True)
        json.dump(out, open(f"runs/t9_batches/{name}/live_lag.json", "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
