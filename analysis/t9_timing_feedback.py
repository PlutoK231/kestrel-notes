#!/usr/bin/env python3
"""
t9_timing_feedback.py - T9 (owner, 29 Nov: "every time a drone misses its timing ... see the reason
and work it into the next planner"): for every job of every finished run, each PHASE flown against
the plan, WHY it was late (the drones' own wait logs in that phase), and which planner setting has to
absorb it, with the value the measurements call for (90th percentile, D60 a).

After the runs only (our own logs). Plain seeds only (no kill / radio cases), valid runs only.

Phases of one job (n = its number; times on the run's clock; the plan's times + the run's offset +
the GCS's re-timing of that job):
  send       GCS job_sent           vs launch_t            (late = the spare was not ready: see "why")
  pad_wait   spare taking_off - job_start (plan 0)        (pad / column / claim waits)
  climb_out  spare taking_off -> its ride starts           vs ride_t - launch_t   (surveyor jobs)
  ride       ride start -> beside its worker ("in_trail")  vs arrive_t - ride_t
  in_place   beside -> down at 20 m                        vs down_t + descent - arrive_t
  handover   GCS handover           vs handover_t
  home       handover -> the tired drone landed            vs land_t - handover_t
  swap       landed -> ready again                         vs swap_s
Each late phase gets the waits its drone logged inside it (seconds by kind) as its causes.

Writes runs/t9loop/atlas/TIMING.md (+ timing.json); prints the proposals.
    python3 -m analysis.t9_timing_feedback [--batches b014,b015,...]
"""
import argparse
import collections
import glob
import json
import os

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(REPO, "runs", "t9loop", "atlas")
# wait events with their length field -> the cause name
WAITS = {"takeoff_wait_end": ("waited_s", "pad/column wait before take-off"),
         "safety_hold_end": ("held_s", "safety hold"),
         "approach_wait_end": ("waited_s", "pad approach wait"),
         "gate_wait": ("waited_s", "wait at the pad gate (70 m)"),
         "climb_wait_end": ("waited_s", "relieved relay climb wait"),
         "out_on_plan_wait": ("wait_s", "wait for the plan's departure time"),
         "radio_leash_end": ("held_s", "radio leash hold"),
         "descent_recheck_wait": ("waited_s", "descent re-check wait")}
# events that mark a wait without a length: counted
MARKS = {"out_queue": "out-queue pause behind a rider", "home_queue": "home queue for the corridor mouth",
         "takeoff_claim_lost": "take-off claim lost", "ride_late": "ride started late",
         "out_on_plan_late": "left the climb's top late", "mutual_hold_yield": "mutual hold yield",
         "give_way_stay": "give way"}
# Review 9 item 5: the trip home's stages, by the relieved drone's state
STAGE = {"relieved": "climb out", "leaving": "climb out", "climb_wait": "climb out", "riding_home": "ride home",
         "home_corridor": "corridor", "to_pad": "corridor", "at_gate": "gate wait", "pad_approach": "pad approach",
         "landing": "descent + land"}
# phase -> (the planner setting that absorbs it, how)
KNOBS = {
    "send": ("(a consequence: the spare was not ready - see its previous job's home + swap)", None),
    "pad_wait": ("swaps.takeoff_overhead_s", "add the p90 pad wait to the take-off overhead"),
    "climb_out": ("swaps.takeoff_overhead_s", "add the p90 extra climb/corridor time to the take-off overhead"),
    "ride": ("swaps.ride_slack_s", "a ride starting up to this late still catches its pass"),
    "in_place": ("(beside the worker: rides that arrive late shorten the wait at 45 m)", None),
    "handover": ("(the sum of the phases before it)", None),
    "home": ("swaps.timing.home_extra_s", "the tired drone lands this much later than its modelled trip: "
                                          "its next job's spare is ready later"),
    "swap": ("mission.swap_s", "measured battery swap"),
}


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p * len(xs)))] if xs else None


def _events(run_dir):
    out = []
    for line in open(os.path.join(run_dir, "events.jsonl")):
        try:
            out.append(json.loads(line))
        except ValueError:
            pass
    return out


def one(run_dir, label, swap_s):
    sch_p = os.path.join(run_dir, "swap_schedule.json")
    if not (os.path.exists(sch_p) and os.path.exists(os.path.join(run_dir, "events.jsonl"))):
        return []
    sch = json.load(open(sch_p))
    jobs = {int(j["num"]): j for j in sch.get("jobs", [])}
    ev = _events(run_dir)
    hand = [e for e in ev if e.get("kind") == "handover" and e.get("node") == "GCS" and e.get("planned_t") is not None]
    if not hand or int(hand[0]["num"]) not in jobs:
        return []
    h0 = hand[0]
    off = float(h0["planned_t"]) - float(jobs[int(h0["num"])]["handover_t"]) - float(h0.get("retime_s") or 0.0)
    end_t = next((e["t_common_s"] for e in ev if e.get("kind") == "mission_end"), 1e12)
    by_node = collections.defaultdict(list)
    for e in ev:
        if e.get("node"):
            by_node[e["node"]].append(e)
    sent = {int(e["num"]): e for e in ev if e.get("kind") == "job_sent"}
    hby = {int(e["num"]): e for e in hand}
    retime = collections.defaultdict(list)
    repair = {}
    for e in ev:
        if e.get("kind") == "job_retime":
            retime[int(e["num"])].append((e.get("why"), float(e.get("retime_s") or 0.0)))
        elif e.get("kind") == "job_repair":
            repair[int(e["num"])] = e.get("why")

    def first(node, t_from, test, t_to=1e12):
        for e in by_node.get(node, []):
            if t_from - 1e-6 <= e["t_common_s"] <= t_to and test(e):
                return e["t_common_s"]
        return None

    def causes(node, a, b):
        c = collections.Counter()
        if a is None or b is None or b <= a:
            return {}
        for e in by_node.get(node, []):
            t, k = e["t_common_s"], e.get("kind")
            if k in WAITS:
                f, name = WAITS[k]
                w = float(e.get(f) or 0.0)
                if w > 0 and a - 1.0 <= t <= b + 1.0:
                    c[name] += w
            elif k in MARKS and a - 1.0 <= t <= b + 1.0:
                c[MARKS[k]] += float(e.get("late_s") or 0.0) if k in ("ride_late", "out_on_plan_late") else 1.0
        return dict(c)

    rows = []
    for num, j in sorted(jobs.items()):
        if num not in sent or sent[num]["t_common_s"] >= end_t:
            continue
        sp = sent[num]["spare"]
        R = retime[num][-1][1] if retime[num] else 0.0
        P = lambda k: float(j[k]) + off + R if j.get(k) is not None else None
        st = lambda s, t0, t1=1e12: first(sp, t0, lambda e: e.get("kind") == "state" and e.get("state") == s, t1)
        t_sent = sent[num]["t_common_s"]
        t_js = first(sp, t_sent - 2.0, lambda e: e.get("kind") == "job_start" and int(e.get("num", -1)) == num)
        if t_js is None:
            continue
        t_to = st("taking_off", t_js)
        t_ride = first(sp, t_js, lambda e: e.get("kind") in ("ride_wait", "ride_late")) or st("riding_out", t_js)
        t_rs = st("riding_out", t_js)
        t_trail = first(sp, t_js, lambda e: e.get("kind") in ("in_trail", "relay_side_in_place"))
        t_in = st("in_place", t_js)
        r = {"run": label, "num": num, "kind": j["kind"], "pos": j["pos"], "spare": sp, "phases": {}}
        ph = r["phases"]
        ph["send"] = {"late": round(t_sent - (float(j["launch_t"]) + off), 1),
                      "retimed_s": round(R, 1), "why": [w for w, _ in retime[num]] + ([f"repair:{repair[num]}"] if num in repair else [])}
        if t_to is not None:
            ph["pad_wait"] = {"flown": round(t_to - t_js, 1), "planned": 0.0, "causes": causes(sp, t_js, t_to)}
        if t_to is not None and t_rs is not None and j.get("ride_t") is not None:
            # (the wait at the corridor exit up to the ride start is plan, not lateness: measured to the
            # ride's real start, against the plan's ride start)
            ph["climb_out"] = {"flown": round(t_rs - t_to, 1), "planned": round(float(j["ride_t"]) - float(j["launch_t"]), 1),
                               "causes": causes(sp, t_to, t_rs)}
        if t_rs is not None and t_trail is not None and j.get("ride_t") is not None and j.get("arrive_t") is not None:
            ph["ride"] = {"flown": round(t_trail - t_rs, 1), "planned": round(float(j["arrive_t"]) - float(j["ride_t"]), 1),
                          "causes": causes(sp, t_rs, t_trail)}
        if t_in is not None:
            ph["in_place"] = {"late": round(t_in - P("down_t"), 1) if P("down_t") else None,
                              "causes": causes(sp, t_trail or t_in, t_in)}
        if num in hby:
            th = hby[num]["t_common_s"]
            ph["handover"] = {"late": round(th - (float(j["handover_t"]) + off), 1)}
            tired = hby[num]["frm"]
            t_l = first(tired, th, lambda e: e.get("kind") == "landed" and e.get("relieved") == num)
            # (a trip that ends after the mission end is the end's business - D63 - not the planner's
            # in-mission trip model: left out, b016 p90 was +2,193 s from the end stalls)
            if t_l is not None and j.get("land_t") is not None and t_l < end_t:
                ph["home"] = {"flown": round(t_l - th, 1), "planned": round(float(j["land_t"]) - float(j["handover_t"]), 1),
                              "causes": causes(tired, th, t_l), "drone": tired}
                # T9 Review 9 item 5: where the trip home's time goes, by the tired drone's own states
                seq = [(e["t_common_s"], e.get("state")) for e in by_node.get(tired, [])
                       if e.get("kind") == "state" and th - 0.5 <= e["t_common_s"] <= t_l + 0.5]
                stages = collections.defaultdict(float)
                for (ta, sa), (tb, _sb) in zip(seq, seq[1:] + [(t_l, "landed")]):
                    stages[STAGE.get(sa, "other")] += max(0.0, tb - ta)
                ph["home"]["stages"] = {k: round(v, 1) for k, v in stages.items()}
                t_r = first(tired, t_l, lambda e: e.get("kind") == "state" and e.get("state") == "ready")
                if t_r is not None:
                    ph["swap"] = {"flown": round(t_r - t_l, 1), "planned": float(swap_s)}
        rows.append(r)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batches", default=None, help="comma list (default: every b0xx batch)")
    a = ap.parse_args()
    import yaml
    swap_s = yaml.safe_load(open(os.path.join(REPO, "mission", "config", "mission.yaml")))["mission"]["swap_s"]
    want = set(a.batches.split(",")) if a.batches else None
    rows = []
    for d in sorted(glob.glob(os.path.join(REPO, "runs", "t9_batches", "b*", "*", "run_dir.txt"))):
        b, lab = d.split(os.sep)[-3], d.split(os.sep)[-2]
        if want and b not in want:
            continue
        folder = os.path.dirname(d)
        chk = os.path.join(folder, "t9_check.json")
        if not os.path.exists(chk):
            continue
        if not ((json.load(open(chk)).get("batch_result") or {}).get("health") or {}).get("valid", True):
            continue
        cmd = open(os.path.join(folder, "stdout.log")).readline()
        if "--kill" in cmd or "--radio" in cmd:
            continue
        run_dir = open(d).read().strip()
        if os.path.isdir(run_dir):
            rows += one(run_dir, f"{b}/{lab}", swap_s)
    os.makedirs(OUT, exist_ok=True)
    json.dump(rows, open(os.path.join(OUT, "timing.json"), "w"), indent=1)
    md = ["# T9 timing feedback: every phase flown against the plan, why, and what the planner must absorb", "",
          f"{len(rows)} jobs from {len({r['run'] for r in rows})} plain runs"
          f"{' (' + a.batches + ')' if a.batches else ''}. Extra = flown - planned (s); positive = slower "
          "than the plan. Causes: the drones' own waits inside that phase (s, or a count).", "",
          "| phase | jobs | extra median | extra p75 | extra p90 | extra max | share > 2 s | main causes (total) | planner setting |",
          "|---|---|---|---|---|---|---|---|---|"]
    props = []
    for p in ("send", "pad_wait", "climb_out", "ride", "in_place", "handover", "home", "swap"):
        xs, cs = [], collections.Counter()
        for r in rows:
            x = r["phases"].get(p)
            if not x:
                continue
            v = x["late"] if "late" in x else x["flown"] - x["planned"]
            if v is None:
                continue
            xs.append(v)
            for k, w in (x.get("causes") or {}).items():
                cs[k] += w
            for w in x.get("why") or []:
                cs[f"spare {w}"] += 1
        if not xs:
            continue
        top = "; ".join(f"{k} {v:.0f}" for k, v in cs.most_common(4)) or "-"
        knob = KNOBS[p][0]
        md.append(f"| {p} | {len(xs)} | {pct(xs, .5):.1f} | {pct(xs, .75):.1f} | {pct(xs, .9):.1f} | {max(xs):.1f} | "
                  f"{100 * sum(x > 2 for x in xs) / len(xs):.0f} % | {top} | {knob} |")
        if KNOBS[p][1] and pct(xs, .9) > 2.0:
            props.append((p, knob, round(pct(xs, .9), 1), KNOBS[p][1]))
    md += ["", "## Where the trip home's time goes (T9 Review 9 item 5; s, by the relieved drone's states)", "",
           "| stage | trips | median | p90 | max | total |", "|---|---|---|---|---|---|"]
    st = collections.defaultdict(list)
    for r in rows:
        h = r["phases"].get("home")
        for k, v in ((h or {}).get("stages") or {}).items():
            st[k].append(v)
    tot = [r["phases"]["home"]["flown"] for r in rows if r["phases"].get("home")]
    for k in ("climb out", "ride home", "corridor", "gate wait", "pad approach", "descent + land", "other"):
        if st.get(k):
            xs = st[k]
            md.append(f"| {k} | {len(xs)} | {pct(xs, .5):.1f} | {pct(xs, .9):.1f} | {max(xs):.1f} | {sum(xs):.0f} |")
    if tot:
        md.append(f"| **whole trip** | {len(tot)} | {pct(tot, .5):.1f} | {pct(tot, .9):.1f} | {max(tot):.1f} | {sum(tot):.0f} |")
    md += ["", "## What the next planner must absorb (p90 of the extra time, D60 a)", ""]
    for p, knob, v, how in props:
        md.append(f"- **{p}: {knob} +{v} s** - {how}.")
    if not props:
        md.append("- nothing above 2 s at the 90th percentile.")
    md += ["", "## The 15 latest handovers, phase by phase", "",
           "| run | job | kind pos | send late (why) | pad wait | climb/corridor extra | ride extra | handover late | home extra (causes) |",
           "|---|---|---|---|---|---|---|---|---|"]
    def ex(x):
        return None if not x else (x["late"] if "late" in x else round(x["flown"] - x["planned"], 1))
    worst = sorted((r for r in rows if r["phases"].get("handover")), key=lambda r: -r["phases"]["handover"]["late"])[:15]
    for r in worst:
        q = r["phases"]
        hc = ", ".join(f"{k} {v:.0f}" for k, v in sorted((q.get("home") or {}).get("causes", {}).items(), key=lambda kv: -kv[1])[:2])
        md.append(f"| {r['run']} | {r['num']} | {r['kind']} {r['pos']} | {ex(q.get('send'))} ({', '.join(q['send']['why']) or '-'}) | "
                  f"{ex(q.get('pad_wait'))} | {ex(q.get('climb_out'))} | {ex(q.get('ride'))} | {ex(q.get('handover'))} | "
                  f"{ex(q.get('home'))} ({hc or '-'}) |")
    open(os.path.join(OUT, "TIMING.md"), "w").write("\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()
