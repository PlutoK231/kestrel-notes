#!/usr/bin/env python3
"""
replay.py - T9 Review 6 item 1: the REPLAY LIBRARY. Every earlier failing T9 dry run (and the
simulator shakedowns' plans, flown dry) as a replayable case, re-run on the current code before
a fix is kept, with a table of which old failures are gone, which remain, and what is NEW.

A case = the exact command of the old run (seed, schedule file, code switches: the first line of
its stdout.log) + its FAILURE SIGNATURE: the first safety breach (kind, the two drones, time) -
what came after it is usually the cascade - and the checks it failed.

    python3 tools/t9loop/replay.py build            # scan runs/t9_batches/b004.. -> tools/t9loop/replay/library.yaml
    python3 tools/t9loop/replay.py batch r001 [--cases a,b] [--set KEY=VALUE ...] [--procs 16]
                                                    # write tools/t9loop/batches/r001.yaml (a dry_batch file)
    python3 tools/t9loop/py.sh tools/t9loop/dry_batch.py tools/t9loop/batches/r001.yaml
    python3 tools/t9loop/replay.py compare r001     # runs/t9_batches/r001/REPLAY.md (+ .json)

Matching (compare): an old first breach REMAINS if the replay has a breach of the same kind
between the same two drones within +-match_s (60 s) of the old time; otherwise it is GONE.
Every replay breach that matches no breach of the old run (any of them, same rule) is NEW.
Only plain-seed cases (no kill / radio cases, D57 a) and only VALID old runs (dry_health) are
taken; at most `per_sig` (2) cases with the same signature, so a batch of 16 failing the same
way becomes 2 cases. Reads finished runs only (after the run, never during one).
"""
import argparse
import glob
import json
import os
import re
import shlex
import sys

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
LIB = os.path.join(REPO, "tools", "t9loop", "replay", "library.yaml")
BATCHES = ["b004", "b005", "b006", "b007", "b008", "b009", "b010", "b011", "b012", "b014", "b015", "b016", "b017", "b018", "b019", "b020", "b021", "b022"]   # (29 Nov: + b010, b011, b012, b014, b015, b016, b017, b018)
# T9 Review 8 item 5: the END STALLS (the run reached the mission end, then not everyone landed) are
# cases too, flown full length; they must end with everyone landed ("end" cases, compare: "landed?")
END_BATCHES = ["b012", "b014", "b015", "b016", "b017", "b018", "b019", "b020", "b021", "b022", "e006"]          # (b013 was stopped after 7 min)
END_PER_BATCH = 2
# ... and the other team's full-length cases (D62: their plan file and batch lines, from their branch
# task/T9-codex; the plan is copied into runs/swap_plans/ with its source named in the case)
PEER_CASES = [
    {"name": "end_x002_s4", "seed": 4, "from": "task/T9-codex runs/t9_batches/x002/s4 (T9X, Codex)",
     "set": ["swaps.round1_backtracks=8", "swaps.later_backtracks=20", "swaps.rescue_window_s=300",
             "swaps.relay_side_angles_deg=[0,35,60,90,-35,-60,-90,180]", "geofence.v.edge_half_width_m=120",
             "swaps.schedule_file=runs/swap_plans/xp001/gap49/ok_11_49_117.json"],
     "plan": "runs/swap_plans/xp001/gap49/ok_11_49_117.json",
     "note": "T9X x002 s4: 16 of 31 handovers, approach waits at 74 m (drones 0 and 5, 24.00 m), never landed"},
]
MATCH_S = 60.0


def breaches(run_dir):
    """Every separation / geofence breach the run's monitor logged: [(kind, a, b, t, value)],
    one per episode (the first report of it). b is '' for a geofence breach."""
    out = []
    ev = os.path.join(run_dir, "events.jsonl")
    if not os.path.exists(ev):
        return out
    seen = set()
    for line in open(ev):
        try:
            e = json.loads(line)
        except ValueError:
            continue
        if e.get("kind") != "SAFETY_BREACH":
            continue
        for b in e.get("breaches") or []:
            kind = b[0]
            if kind == "separation":
                a, c = sorted(b[1:3])
                val, t = b[3], b[4] if len(b) > 4 else e.get("t_common_s")
            else:
                a, c = b[1], ""
                val, t = str(b[2])[:60] if len(b) > 2 else "", e.get("t_common_s")
            key = (kind, a, c, round(float(t) / 5.0))
            if key in seen:
                continue
            seen.add(key)
            out.append((kind, a, c, round(float(t), 1), val))
    out.sort(key=lambda x: x[3])
    return out


def parse_cmd(line):
    """The old run's command line -> (seed, [set], plain?)."""
    a = shlex.split(line)
    seed, sets, plain = 1, [], True
    for i, x in enumerate(a):
        if x == "--seed":
            seed = int(a[i + 1])
        elif x == "--set":
            sets.append(a[i + 1])
        elif x in ("--kill", "--radio"):
            plain = False
    return seed, sets, plain


def build(args):
    cases, per = [], {}
    sources = []
    for b in BATCHES:
        for d in sorted(glob.glob(os.path.join(REPO, "runs", "t9_batches", b, "*", ""))):
            sources.append((b, d))
    for b, d in sources:
        lab = os.path.basename(d.rstrip("/"))
        chk, log, rdf = (os.path.join(d, f) for f in ("t9_check.json", "stdout.log", "run_dir.txt"))
        if not (os.path.exists(chk) and os.path.exists(log) and os.path.exists(rdf)):
            continue
        c = json.load(open(chk))
        br = c.get("batch_result") or {}
        if c.get("pass") or br.get("passed"):
            continue
        if not (br.get("health") or {}).get("valid", True):
            continue
        seed, sets, plain = parse_cmd(open(log).readline())
        if not plain:
            continue
        run_dir = open(rdf).read().strip()
        bl = breaches(run_dir)
        fails = sorted(set(br.get("failures") or c.get("failures") or []))
        first = bl[0] if bl else None
        plan = next((s.split("=", 1)[1] for s in sets if s.startswith("swaps.schedule_file=")), None)
        sig = (plan, first[0], first[1], first[2], round(first[3] / 30.0)) if first else (plan, "none", tuple(fails))
        per[sig] = per.get(sig, 0) + 1
        if per[sig] > args.per_sig:
            continue
        cases.append({"name": f"{b}_{lab}", "from": os.path.relpath(run_dir, REPO), "seed": seed, "set": sets,
                      "plan": plan, "first": list(first) if first else None,
                      "breaches": [list(x) for x in bl], "failed": fails,
                      "same_as": per[sig]})
    # the simulator shakedowns' plans, flown dry on seed 1 (their command: the queue's runner.log)
    for log in sorted(glob.glob(os.path.join(REPO, "runs", "t9loop", "sitl", "*", "runner.log"))):
        m = re.search(r"mission\.run (.*)", open(log).read())
        if not m:
            continue
        a = shlex.split(m.group(1).splitlines()[0])
        sets = [a[i + 1] for i, x in enumerate(a) if x == "--set"]
        tag = next((x.split("=", 1)[1] for x in sets if x.startswith("mission.run_tag=")), None)
        if not tag or not any(x.startswith("swaps.schedule_file=") for x in sets):
            continue
        dirs = sorted(glob.glob(os.path.join(REPO, "runs", f"mpstme_skyquest_{tag}_*", "events.jsonl")))
        if not dirs:
            continue
        run_dir = os.path.dirname(dirs[-1])
        bl = breaches(run_dir)
        name = "sim_" + tag.split("_")[-1] + "_" + os.path.basename(run_dir).rsplit("T", 1)[-1][:4]
        if not bl or any(c["name"] == name for c in cases):
            continue
        sets = [x for x in sets if not x.startswith(("mission.run_tag=", "mission.mode="))]
        # the simulator's drones carry other names (T9-98, mapped by spawn pad): back to the plan's
        plan_f = next(x.split("=", 1)[1] for x in sets if x.startswith("swaps.schedule_file="))
        try:
            sys.path.insert(0, REPO)
            from mission.swap_plan import rename_schedule
            _d, ren = rename_schedule(json.load(open(os.path.join(REPO, plan_f))),
                                      json.load(open(os.path.join(run_dir, "manifest.json"))))
            back = {new: old for old, new in ren.items()}
        except Exception as exc:                  # (a run whose names cannot be mapped is left out)
            print(f"  {tag}: names not mapped ({exc}); left out")
            continue
        bl = sorted(((k, *sorted((back.get(a, a), back.get(b, b))), t, v) if b else (k, back.get(a, a), b, t, v)
                     for k, a, b, t, v in bl), key=lambda x: x[3])
        cases.append({"name": name, "from": os.path.relpath(run_dir, REPO), "seed": 1,
                      "set": sets, "plan": next(x.split("=", 1)[1] for x in sets if x.startswith("swaps.schedule_file=")),
                      "first": list(bl[0]), "breaches": [list(x) for x in bl], "failed": [], "same_as": 1,
                      "note": "simulator trace, replayed dry (drone names: plan names, T9-98)"})
    # Review 8 item 5: end stalls (plain seeds that reached the mission end and did not all land)
    for b in END_BATCHES:
        n_b = 0
        for d in sorted(glob.glob(os.path.join(REPO, "runs", "t9_batches", b, "*", ""))):
            lab = os.path.basename(d.rstrip("/"))
            chk, log, rdf = (os.path.join(d, f) for f in ("t9_check.json", "stdout.log", "run_dir.txt"))
            if n_b >= END_PER_BATCH or not all(os.path.exists(x) for x in (chk, log, rdf)):
                continue
            c = json.load(open(chk))
            br = c.get("batch_result") or {}
            fails = sorted(set(br.get("failures") or c.get("failures") or []))
            if c.get("pass") or not (br.get("health") or {}).get("valid", True) or "landed" not in fails:
                continue
            seed, sets, plain = parse_cmd(open(log).readline())
            run_dir = open(rdf).read().strip()
            ev = os.path.join(run_dir, "events.jsonl")
            if not plain or not os.path.exists(ev) or '"mission_end"' not in open(ev).read():
                continue
            n_b += 1
            cases.append({"name": f"end_{b}_{lab}", "from": os.path.relpath(run_dir, REPO), "seed": seed, "set": sets,
                          "plan": next((x.split("=", 1)[1] for x in sets if x.startswith("swaps.schedule_file=")), None),
                          "first": None, "breaches": [list(x) for x in breaches(run_dir)], "failed": fails,
                          "same_as": n_b, "end": True,
                          "note": "end stall (Review 8 item 5): reached the mission end, not everyone landed"})
    for pc in PEER_CASES:
        if os.path.exists(os.path.join(REPO, pc["plan"])):
            cases.append(dict(pc, first=None, breaches=[], failed=["landed"], same_as=1, end=True))
        else:
            print(f"  {pc['name']}: plan {pc['plan']} missing; left out")
    os.makedirs(os.path.dirname(LIB), exist_ok=True)
    with open(LIB, "w") as f:
        f.write("# T9 replay library (Review 6 item 1), written by tools/t9loop/replay.py build. Do not edit by hand:\n"
                "# add cases by re-running build after a batch has been read.\n")
        yaml.safe_dump({"match_s": MATCH_S, "cases": cases}, f, sort_keys=False, width=200)
    print(f"{len(cases)} cases -> {os.path.relpath(LIB, REPO)}")
    for c in cases:
        print(f"  {c['name']:<28} seed {c['seed']:>3}  first {c['first']}")


def batch(args):
    lib = yaml.safe_load(open(LIB))
    want = set(args.cases.split(",")) if args.cases else None
    runs = []
    for c in lib["cases"]:
        if want and c["name"] not in want:
            continue
        # the old run's switches first, then this replay's (--set wins: the code under test)
        r = {"label": c["name"], "seed": c["seed"], "set": list(c["set"]) + list(args.set)}
        if args.quick and c["first"]:
            # quick: end a few minutes after the old first breach (the old failure and what follows it
            # soon; a full replay - no --quick - flies every case to its end)
            r["max_sim_s"] = round(float(c["first"][3]) + args.quick_after_s)
        runs.append(r)
    doc = {"name": args.name, "note": f"replay library ({len(runs)} cases{', quick' if args.quick else ''}){' + ' + ' '.join(args.set) if args.set else ''}",
           "procs": args.procs, "speedup": 1.0, "max_min": args.max_min, "replay": True, "runs": runs}
    p = os.path.join(REPO, "tools", "t9loop", "batches", f"{args.name}.yaml")
    with open(p, "w") as f:
        f.write("# T9 replay batch (tools/t9loop/replay.py batch). Compare: replay.py compare " + args.name + "\n")
        yaml.safe_dump(doc, f, sort_keys=False, width=200)
    print(f"{len(runs)} runs -> {os.path.relpath(p, REPO)}")


def _match(x, others, ms):
    return any(o[0] == x[0] and o[1] == x[1] and o[2] == x[2] and abs(float(o[3]) - float(x[3])) <= ms for o in others)


def _limit_t(name, case, run_dir):
    """The sim time (run clock) at which a QUICK replay case was stopped, or None (flown to its end).
    T9-119: once the time limit stops a run, every waiting drone leaves its wait loop (r003: two
    landers came down onto drones still on their pads 1-3 s after the limit). Such breaches are
    shutdown leftovers, not new failures: compare lists them apart ("after limit")."""
    try:
        doc = yaml.safe_load(open(os.path.join(REPO, "tools", "t9loop", "batches", f"{name}.yaml")))
        r = next(x for x in doc["runs"] if x["label"] == case)
        if not r.get("max_sim_s"):
            return None
        with open(os.path.join(run_dir, "events.jsonl")) as f:
            t0 = float(json.loads(f.readline())["t_common_s"])   # the run_start event
        return t0 + float(r["max_sim_s"])
    except Exception:
        return None


def compare(args):
    lib = {c["name"]: c for c in yaml.safe_load(open(LIB))["cases"]}
    ms = float(yaml.safe_load(open(LIB)).get("match_s", MATCH_S))
    root = os.path.join(REPO, "runs", "t9_batches", args.name)
    rows, tot = [], {"gone": 0, "remains": 0, "new": 0, "after_limit": 0, "pass": 0, "cases": 0}
    for name, c in lib.items():
        d = os.path.join(root, name)
        rdf = os.path.join(d, "run_dir.txt")
        if not os.path.exists(os.path.join(d, "t9_check.json")) or not os.path.exists(rdf):
            continue
        chk = json.load(open(os.path.join(d, "t9_check.json")))
        br = chk.get("batch_result") or {}
        run_dir = open(rdf).read().strip()
        bl = breaches(run_dir)
        old = [tuple(x) for x in c["breaches"]]
        first = tuple(c["first"]) if c["first"] else None
        state = "no breach before" if first is None else ("REMAINS" if _match(first, bl, ms) else "gone")
        new = [x for x in bl if not _match(x, old, ms)]
        lim = _limit_t(args.name, name, run_dir)
        late = [x for x in new if lim is not None and float(x[3]) >= lim]      # (T9-119)
        new = [x for x in new if x not in late]
        tot["after_limit"] += len(late)
        ok = bool(chk.get("pass") or br.get("passed"))
        valid = (br.get("health") or {}).get("valid", True)
        tot["cases"] += 1
        tot["pass"] += ok
        tot["gone"] += state == "gone"
        tot["remains"] += state == "REMAINS"
        tot["new"] += len(new)
        if c.get("end"):
            # (Review 8 item 5: an end case must end with everyone landed)
            fn = set(br.get("failures") or chk.get("failures") or [])
            state = "ALL LANDED" if "landed" not in fn else "NOT LANDED"
            tot["end_cases"] = tot.get("end_cases", 0) + 1
            tot["end_landed"] = tot.get("end_landed", 0) + (state == "ALL LANDED")
        rows.append({"case": name, "valid": valid, "pass": ok, "old_first": first, "old_first_now": state,
                     "new": new, "after_limit": late, "failed_now": sorted(set(br.get("failures") or chk.get("failures") or [])),
                     "failed_before": c["failed"]})
    md = [f"# Replay {args.name}", "",
          f"{tot['cases']} cases: {tot['pass']} pass; old first breach gone in {tot['gone']}, remains in "
          f"{tot['remains']}; {tot['new']} NEW breaches (not in the old run); {tot['after_limit']} more "
          "after the quick time limit (shutdown leftovers, not counted)." +
          (f" End cases (Review 8 item 5): {tot.get('end_landed', 0)} of {tot['end_cases']} ended with everyone landed."
           if tot.get("end_cases") else ""), "",
          "| case | valid | result | old first breach | now | new breaches (kind, drones, t) | after limit | failed now |",
          "|---|---|---|---|---|---|---|---|"]
    fmt = lambda x: f"{x[0]} {x[1][-2:]}{(' vs ' + x[2][-2:]) if x[2] else ''} @{x[3]:.0f} s ({x[4]})"
    for r in rows:
        md.append(f"| {r['case']} | {'yes' if r['valid'] else 'NO'} | {'PASS' if r['pass'] else 'FAIL'} | "
                  f"{fmt(r['old_first']) if r['old_first'] else '-'} | {r['old_first_now']} | "
                  f"{'; '.join(fmt(x) for x in r['new'][:4]) + (' ...' if len(r['new']) > 4 else '') or '-'} | "
                  f"{len(r['after_limit'])} | {', '.join(r['failed_now'])} |")
    open(os.path.join(root, "REPLAY.md"), "w").write("\n".join(md) + "\n")
    json.dump({"totals": tot, "rows": rows}, open(os.path.join(root, "REPLAY.json"), "w"), indent=1, default=str)
    print("\n".join(md))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("build")
    b.add_argument("--per-sig", type=int, default=2)
    t = sub.add_parser("batch")
    t.add_argument("name")
    t.add_argument("--cases", default=None)
    t.add_argument("--set", action="append", default=[])
    t.add_argument("--procs", type=int, default=16)
    t.add_argument("--max-min", type=int, default=150)
    t.add_argument("--quick", action="store_true", help="end each case quick_after_s after its old first breach")
    t.add_argument("--quick-after-s", type=float, default=300.0)
    c = sub.add_parser("compare")
    c.add_argument("name")
    a = ap.parse_args()
    {"build": build, "batch": batch, "compare": compare}[a.cmd](a)


if __name__ == "__main__":
    main()
