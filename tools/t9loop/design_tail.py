#!/usr/bin/env python3
# design_tail.py - T9 design aid (T9-164): place design rows one at a time on top of a design file.
#   bash tools/t9loop/py.sh tools/t9loop/design_tail.py <design.yaml> <out.yaml> <rows.yaml>
# rows.yaml: [pos, lo, hi, step] (scan; picks the earliest fit at which the place lasts the end) or [pos, H] / [pos, H, spare] (fixed).
# Design aid: place my chosen tail rows one at a time; each at the first time in its window that the
# planner's own checks accept (SwapPlanner.schedule_design scan). Order and windows are mine.
import sys, yaml, time
sys.path.insert(0, ".")
from mission.tools.t9_design import build, pos_of
def full(n): return n if n is None or str(n).startswith("ardupilot") else f"ardupilot_iris_gimbal_{n}"
def rowdict(r):
    d = {"pos": pos_of(r[0]), "H": float(r[1])}
    if len(r) > 2 and r[2] is not None: d["spare"] = full(r[2])
    if len(r) > 4 and r[4]: d["land_pad"] = r[4]
    return d
src, out = sys.argv[1], sys.argv[2]
y = yaml.safe_load(open(src))
rows = list(y["rows"])
plan = yaml.safe_load(open(sys.argv[3]))       # [[pos, lo, hi, step], ...] or [pos, H] fixed
for item in plan:
    t = time.time()
    if len(item) in (2, 3):              # fixed: [pos, H] or [pos, H, spare]
        lo = hi = float(item[1]); step = 1
    else:
        lo, hi, step = map(float, item[1:])
    sp, spares, *_ = build(y)
    if len(item) == 3:                   # a fixed row with its spare: just try it
        jobs, probs, rep = sp.schedule_design([rowdict(r) for r in rows + [list(item)]], spares)
        bad = [q for q in probs if not q.startswith("not complete")]
        if bad:
            print(f"{item}: does not fit: {bad[0][:200]}"); break
        rows.append(list(item)); print(f"{item[0]}: placed at {item[1]} (fixed, spare {item[2]}; {time.time()-t:.0f} s)", flush=True)
        y["rows"] = rows; yaml.safe_dump(y, open(out, "w"), default_flow_style=None, sort_keys=False)
        continue
    jobs, probs, rep = sp.schedule_design([rowdict(r) for r in rows], spares, scan=(pos_of(item[0]), lo, hi, step))
    probs = [q for q in probs if not q.startswith("not complete")]
    if probs:
        print("rows before do not fit:", probs[:1]); break
    s = rep.get("scan") or {}
    fits = [h for h, spn, _w in s.get("times", []) if spn]
    if not fits:
        import collections
        bad = collections.Counter(w.split("(")[0][:50] for _h, spn, w in s.get("times", []) if not spn)
        print(f"{item[0]} {lo:.0f}-{hi:.0f}: NONE fits ({time.time()-t:.0f} s); misses {bad.most_common(4)}")
        for h, spn, w in s.get("times", [])[:40]:
            print("    ", h, w[:140])
        break
    # the earliest fitting time at which this place's drone then lasts the end (else the latest fit)
    pick = None
    for h in fits:
        sp2, spares2, *_ = build(y)
        _j, pr2, rep2 = sp2.schedule_design([rowdict(r) for r in rows + [[item[0], h]]], spares2)
        if not [q for q in pr2 if not q.startswith("not complete")] and                 not any(tuple(x["pos"]) == pos_of(item[0]) for x in rep2["left"]):
            pick = h
            break
    lasts = pick is not None
    pick = fits[0] if pick is None else pick          # (not the last relief: the earliest fit)
    rows.append([item[0], pick])
    print(f"{item[0]}: placed at {pick:.0f} ({'lasts the end' if lasts else 'DOES NOT last the end'}; fits {fits[0]:.0f}-{fits[-1]:.0f}, {len(fits)} times; {time.time()-t:.0f} s)", flush=True)
    y["rows"] = rows
    yaml.safe_dump(y, open(out, "w"), default_flow_style=None, sort_keys=False)
sp, spares, *_ = build(y)
jobs, probs, rep = sp.schedule_design([rowdict(r) for r in rows], spares)
print("left:", [(x["pos"], round(x["lasts_to"]), round(x["needs"])) for x in rep["left"]])
