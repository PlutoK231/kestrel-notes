#!/usr/bin/env python3
"""
design_reorder.py - T9 design aid (T9-169): place a design's last rows, and when one does not fit,
move it one place EARLIER in the build order and rebuild from there - what the Developer did by hand
for d42-d54. The rows, their windows and the starting order are the Developer's (the design file
plus a rows file); only the order is changed, at most --max-orders times, never to an order seen
before. Each row goes to the earliest fitting time at which its place lasts the D63 end, else the
earliest fitting time (as design_tail.py).

    bash tools/t9loop/py.sh tools/t9loop/design_reorder.py <base design.yaml> <rows.yaml> <out.yaml> [--max-orders 40]

rows.yaml: [[pos, lo, hi, step], ...]. Prints every order tried and where it stopped; writes the first
order that places every row to out.yaml (rows of the base + the placed rows).
"""
import argparse
import sys

import yaml

sys.path.insert(0, ".")
from mission.tools.t9_design import build, pos_of     # noqa: E402


def full(n):
    return n if n is None or str(n).startswith("ardupilot") else f"ardupilot_iris_gimbal_{n}"


def rowdict(r):
    d = {"pos": pos_of(r[0]), "H": float(r[1])}
    if len(r) > 2 and r[2] is not None:
        d["spare"] = full(r[2])
    if len(r) > 4 and r[4]:
        d["land_pad"] = r[4]
    return d


def place(design, rows, item):
    """The time for one more row [pos, lo, hi, step] after `rows`, or (None, why)."""
    pos, lo, hi, step = item[0], float(item[1]), float(item[2]), float(item[3])
    sp, spares, *_ = build(design)
    _j, probs, rep = sp.schedule_design([rowdict(r) for r in rows], spares, scan=(pos_of(pos), lo, hi, step))
    probs = [q for q in probs if not q.startswith("not complete")]
    if probs:
        return None, "rows before do not fit: " + probs[0][:120]
    fits = [h for h, spn, _w in (rep.get("scan") or {}).get("times", []) if spn]
    if not fits:
        import collections
        bad = collections.Counter(w.split("(")[0][:40] for _h, spn, w in (rep.get("scan") or {}).get("times", []) if not spn)
        return None, "no fit: " + "; ".join(f"{k} x{v}" for k, v in bad.most_common(3))
    for h in fits:                                   # the earliest at which the place then lasts the end
        sp2, spares2, *_ = build(design)
        _j, pr2, rep2 = sp2.schedule_design([rowdict(r) for r in rows + [[pos, h]]], spares2)
        if not [q for q in pr2 if not q.startswith("not complete")] and \
                not any(tuple(x["pos"]) == pos_of(pos) for x in rep2["left"]):
            return h, "lasts the end"
    return fits[0], "earliest fit (does not last the end yet)"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("base")
    ap.add_argument("rows")
    ap.add_argument("out")
    ap.add_argument("--max-orders", type=int, default=40)
    a = ap.parse_args()
    design = yaml.safe_load(open(a.base))
    base = [list(r) for r in design["rows"]]
    items = [list(x) for x in yaml.safe_load(open(a.rows))]
    order = list(range(len(items)))
    seen = set()
    placed_cache = {}                                # prefix of the order -> placed rows (reuse work)
    for attempt in range(a.max_orders):
        key = tuple(order)
        seen.add(key)
        rows = list(base)
        k0 = 0
        for k in range(len(order), 0, -1):           # the longest prefix already placed
            if tuple(order[:k]) in placed_cache:
                rows, k0 = list(placed_cache[tuple(order[:k])]), k
                break
        fail = None
        for k in range(k0, len(order)):
            it = items[order[k]]
            h, why = place(design, rows, it)
            if h is None:
                fail = (k, why)
                break
            # the LAST planned relief of a place must last the D63 end: if not, it fails here too
            last = not any(items[j][0] == it[0] for j in order[k + 1:])
            if last and why != "lasts the end":
                fail = (k, "its last relief does not last the end")
                break
            rows.append([it[0], h])
            placed_cache[tuple(order[:k + 1])] = list(rows)
            print(f"  [{attempt}] {it[0]} at {h:.0f} ({why})", flush=True)
        names = " ".join(items[i][0] for i in order)
        if fail is None:
            sp, spares, *_ = build(design)
            _j, _p, rep = sp.schedule_design([rowdict(r) for r in rows], spares)
            print(f"order {attempt}: {names}: ALL PLACED; still open: {[x['pos'] for x in rep['left']]}", flush=True)
            yaml.safe_dump(dict(design, rows=rows), open(a.out, "w"), default_flow_style=None, sort_keys=False)
            print("WROTE", a.out)
            if not rep["left"]:
                return 0
            return 2
        k, why = fail
        print(f"order {attempt}: {names}: stops at {items[order[k]][0]} ({why})", flush=True)
        if k == 0:
            print("the first row does not fit at all; stop"); return 1
        # the failing row one place earlier; if that order was tried already, two places, and so on
        for back in range(1, k + 1):
            cand = order[:k - back] + [order[k]] + order[k - back:k] + order[k + 1:]
            if tuple(cand) not in seen:
                order = cand
                break
        else:
            print("every earlier place tried; stop"); return 1
    print("no order placed every row")
    return 1


if __name__ == "__main__":
    sys.exit(main())
