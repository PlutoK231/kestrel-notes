#!/usr/bin/env python3
"""
t9_plan_adherence.py - T9: how far every run's handovers drift from their plan, phase by phase
(after the runs only; our own events).

For every T9 run folder with a swap_schedule.json (the plan it flew) and events.jsonl:
  plan clock -> run clock: the offset of the first handover (its event carries planned_t).
  Per job (handover number n), the lateness = flown - planned (s) of:
    takeoff  (the spare's take-off after its job_start)       vs the plan's launch_t
    arrive   (the spare reached its side / trail point)       vs arrive_t
    handover (the GCS's handover event, its own late_s)       vs handover_t
    landed   (the tired drone touched down)                   vs land_t
  plus the GCS's re-timings and repairs of that job, and the waits the drones logged
  (take-off, approach, climb, out-queue, side waits) with their lengths.
Tables: lateness by phase (median / 90th / max), how lateness grows with the job number
(does one delay spread?), which waits cost the most, and every job that ran > 20 s late with why.
Writes runs/t9loop/atlas/ADHERENCE.md and adherence.json.

    python3 -m analysis.t9_plan_adherence
"""
import collections
import glob
import json
import os

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(REPO, "runs", "t9loop", "atlas")
WAITS = {"takeoff_wait_end": "take-off wait (pad / column)", "approach_wait_end": "approach wait (pad)",
         "climb_wait_end": "relieved relay climb wait", "out_on_plan_wait": "spare waits for its plan time",
         "safety_hold_end": "safety hold", "side_wait": "relay spare side wait"}


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p * len(xs)))] if xs else None


def one(run_dir, src, label):
    ev_p, sch_p = os.path.join(run_dir, "events.jsonl"), os.path.join(run_dir, "swap_schedule.json")
    if not (os.path.exists(ev_p) and os.path.exists(sch_p)):
        return None
    sch = json.load(open(sch_p))
    jobs = {int(j["num"]): j for j in sch.get("jobs", [])}
    evs = []
    for line in open(ev_p):
        try:
            evs.append(json.loads(line))
        except ValueError:
            pass
    hand = [e for e in evs if e.get("kind") == "handover" and e.get("node") == "GCS" and e.get("planned_t") is not None]
    if not hand or int(hand[0]["num"]) not in jobs:
        return {"src": src, "label": label, "run_dir": run_dir, "jobs": [], "waits": [], "offset": None}
    h0 = hand[0]
    off = float(h0["planned_t"]) - float(jobs[int(h0["num"])]["handover_t"]) - float(h0.get("retime_s") or 0.0)
    starts, takeoffs, landed, arrive = {}, collections.defaultdict(list), collections.defaultdict(list), {}
    retime, repair = collections.defaultdict(list), collections.defaultdict(list)
    waits = []
    for e in evs:
        k, t, n = e.get("kind"), e.get("t_common_s"), e.get("node")
        if k == "job_start":
            starts[(n, int(e["num"]))] = t
        elif k == "takeoff":
            takeoffs[n].append(t)
        elif k == "landed":
            landed[n].append(t)
        elif k in ("relay_side_in_place", "in_trail") and n is not None:
            arrive.setdefault((n, e.get("num"), k), t)
        elif k == "job_retime":
            retime[int(e["num"])].append((t, e.get("why"), e.get("retime_s")))
        elif k == "job_repair":
            repair[int(e["num"])].append((t, e.get("why"), e.get("spare")))
        if k in WAITS:
            w = e.get("waited_s", e.get("held_s", e.get("wait_s")))
            if k == "side_wait":
                w = e.get("down_in_s")
            if w is not None:
                waits.append({"what": WAITS[k], "node": n, "t": t, "s": float(w)})
    rows = []
    hby = {int(e["num"]): e for e in hand}
    for num, j in sorted(jobs.items()):
        r = {"num": num, "kind": j.get("kind"), "pos": j.get("pos"), "spare": j.get("spare"), "tired": j.get("tired")}
        st = starts.get((j.get("spare"), num))
        if st is not None:
            to = [t for t in takeoffs[j["spare"]] if t >= st - 1.0]
            if to:
                r["takeoff_late_s"] = round(to[0] - (float(j["launch_t"]) + off), 1)
        a = [t for (n, nm, k), t in arrive.items() if n == j.get("spare") and (nm in (None, num))
             and t >= float(j["launch_t"]) + off - 30]
        if a and j.get("arrive_t") is not None:
            r["arrive_late_s"] = round(min(a) - (float(j["arrive_t"]) + off), 1)
        if num in hby:
            r["handover_late_s"] = round(float(hby[num]["t_common_s"]) - (float(j["handover_t"]) + off), 1)
        lt = [t for t in landed.get(j.get("tired"), []) if t >= float(j["handover_t"]) + off - 5]
        if lt and j.get("land_t") is not None:
            r["landed_late_s"] = round(lt[0] - (float(j["land_t"]) + off), 1)
        if retime.get(num):
            r["retimed"] = retime[num]
        if repair.get(num):
            r["repaired"] = repair[num]
        rows.append(r)
    return {"src": src, "label": label, "run_dir": os.path.relpath(run_dir, REPO), "offset": round(off, 2),
            "jobs": rows, "waits": waits}


def main():
    items = []
    for d in sorted(glob.glob(os.path.join(REPO, "runs", "t9_batches", "*", "*", "run_dir.txt"))):
        b, lab = d.split(os.sep)[-3], d.split(os.sep)[-2]
        chk = os.path.join(os.path.dirname(d), "t9_check.json")
        if os.path.exists(chk):
            br = json.load(open(chk)).get("batch_result") or {}
            if not (br.get("health") or {}).get("valid", True):
                continue
        cmd = open(os.path.join(os.path.dirname(d), "stdout.log")).readline()
        if "--kill" in cmd or "--radio" in cmd:
            continue                                   # (plain seeds only: the plan's own drift)
        items.append((open(d).read().strip(), b, lab))
    for rd in sorted(glob.glob(os.path.join(REPO, "runs", "mpstme_skyquest_T9_sim_*"))):
        items.append((rd, "sim", os.path.basename(rd)))
    runs = [r for r in (one(*i) for i in items) if r and r["jobs"]]
    os.makedirs(OUT, exist_ok=True)
    json.dump(runs, open(os.path.join(OUT, "adherence.json"), "w"), indent=1, default=str)
    md = ["# T9 plan adherence: flown minus planned", "",
          f"{len(runs)} plain runs with a plan and at least one handover (dry batches and simulator). Lateness "
          "= flown time minus the plan's time, on the run's clock (offset from the first handover). "
          "Positive = late.", "", "## Lateness by phase (s)", "",
          "| phase | samples | median | 90th | max | share > 10 s late |", "|---|---|---|---|---|---|"]
    for ph in ("takeoff_late_s", "arrive_late_s", "handover_late_s", "landed_late_s"):
        xs = [j[ph] for r in runs for j in r["jobs"] if ph in j]
        if xs:
            md.append(f"| {ph.replace('_late_s', '')} | {len(xs)} | {pct(xs, .5):.1f} | {pct(xs, .9):.1f} | "
                      f"{max(xs):.1f} | {100 * sum(x > 10 for x in xs) / len(xs):.0f} % |")
    md += ["", "## Does a delay spread? Handover lateness by job number (s; simulator runs separately)", "",
           "| job | kind | dry runs | dry median | dry 90th | sim |", "|---|---|---|---|---|---|"]
    by = collections.defaultdict(list)
    sim = {}
    kinds = {}
    for r in runs:
        for j in r["jobs"]:
            if "handover_late_s" in j:
                kinds[j["num"]] = j["kind"]
                if r["src"] == "sim":
                    sim.setdefault(j["num"], []).append(j["handover_late_s"])
                else:
                    by[j["num"]].append(j["handover_late_s"])
    for n in sorted(set(by) | set(sim)):
        xs = by.get(n, [])
        md.append(f"| {n} | {kinds.get(n)} | {len(xs)} | {pct(xs, .5) if xs else '-'} | {pct(xs, .9) if xs else '-'} | "
                  f"{', '.join(str(x) for x in sim.get(n, [])) or '-'} |")
    md += ["", "## What the drones waited for (all plain runs)", "",
           "| wait | times | total s | median s | 90th s | longest s |", "|---|---|---|---|---|---|"]
    wb = collections.defaultdict(list)
    for r in runs:
        for w in r["waits"]:
            wb[w["what"]].append(w["s"])
    for w, xs in sorted(wb.items(), key=lambda kv: -sum(kv[1])):
        md.append(f"| {w} | {len(xs)} | {sum(xs):.0f} | {pct(xs, .5):.1f} | {pct(xs, .9):.1f} | {max(xs):.1f} |")
    md += ["", "## GCS re-timings and repairs (why a job was moved)", "", "| why | re-timed | repaired |", "|---|---|---|"]
    rt, rp = collections.Counter(), collections.Counter()
    for r in runs:
        for j in r["jobs"]:
            for x in j.get("retimed", []):
                rt[str(x[1])] += 1
            for x in j.get("repaired", []):
                rp[str(x[1])] += 1
    for w in sorted(set(rt) | set(rp), key=lambda w: -(rt[w] + rp[w])):
        md.append(f"| {w} | {rt[w]} | {rp[w]} |")
    open(os.path.join(OUT, "ADHERENCE.md"), "w").write("\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()
