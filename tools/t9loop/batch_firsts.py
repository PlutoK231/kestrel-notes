"""Per run of a dry batch: the first time each check went wrong (T9 loop helper).

Usage: python3 tools/t9loop/batch_firsts.py <batch>   (e.g. b009)

Reads only files written after the run (t9_check.json, events.jsonl), never during a run.
Prints, per run: handovers, end reason, first fence exit, first breach (tag), first
connectivity gap, and the event kinds that look like trouble (holds, repairs, lost).
"""
import collections
import json
import os
import sys

batch = sys.argv[1]
root = os.path.join("runs", "t9_batches", batch)
for label in sorted(os.listdir(root), key=lambda s: (len(s), s)):
    p = os.path.join(root, label, "t9_check.json")
    if not os.path.isfile(p):
        continue
    d = json.load(open(p))
    br = d.get("batch_result", {}) or {}
    out = [label]
    for f in d.get("failures", []):
        for k, v in f.items():
            if k == "geofence":
                o = v.get("outside", [])
                if o:
                    out.append("fence %s@%.0f(%d pts)" % (o[0][0][-2:].strip("_"), o[0][1], len(o)))
            elif k == "connectivity":
                g = v.get("gap_times", {})
                firsts = sorted((t[0], n) for n, t in g.items() if t)
                if firsts:
                    out.append("conn first gap %.0f (%d drones)" % (firsts[0][0], len(firsts)))
            elif k == "coverage":
                out.append("coverage " + json.dumps(v)[:120])
            elif k not in ("battery", "separation"):
                out.append("%s %s" % (k, json.dumps(v)[:100]))
    tags = d.get("breach_tags") or (d.get("checks", {}).get("separation", {}) or {}).get("breach_tags")
    print("  ".join(out))
    rd = open(os.path.join(root, label, "run_dir.txt")).read().strip()
    ev = os.path.join(rd, "events.jsonl")
    c = collections.Counter()
    firsts = {}
    if os.path.isfile(ev):
        for line in open(ev):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            k = e.get("kind")
            c[k] += 1
            firsts.setdefault(k, e.get("t_common_s"))
    trouble = [(k, n, firsts[k]) for k, n in c.items()
               if any(w in str(k) for w in ("hold", "lost", "repair", "late", "fail", "breach", "wait", "rejob", "abort"))]
    for k, n, t in sorted(trouble, key=lambda x: (x[2] or 0)):
        print("    %-34s n=%-4d first %.0f" % (k, n, t or -1))
