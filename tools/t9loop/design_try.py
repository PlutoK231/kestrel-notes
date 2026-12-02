#!/usr/bin/env python3
# design_try.py - T9 design aid (T9-164): one row over a grid of handover times x spares, on top of a design file.
#   bash tools/t9loop/py.sh tools/t9loop/design_try.py <design.yaml> <pos> <lo> <hi> <step> <spare,spare,...>
# prints per spare and time: LASTS (fits and lasts the end), fits, or the first failing check.
import sys, yaml
sys.path.insert(0, ".")
from mission.tools.t9_design import build, pos_of
def full(n): return n if str(n).startswith("ardupilot") else f"ardupilot_iris_gimbal_{n}"
def rd(r):
    d = {"pos": pos_of(r[0]), "H": float(r[1])}
    if len(r) > 2 and r[2] is not None: d["spare"] = full(r[2])
    if len(r) > 4 and r[4]: d["land_pad"] = r[4]
    return d
y = yaml.safe_load(open(sys.argv[1])); pos = sys.argv[2]; lo, hi, st = map(float, sys.argv[3:6]); spares_try = sys.argv[6].split(",")
for spn in spares_try:
    H = lo; res = []
    while H <= hi:
        sp, spares, *_ = build(y)
        _j, pr, rep = sp.schedule_design([rd(r) for r in y["rows"]] + [rd([pos, H, spn])], spares)
        bad = [q for q in pr if not q.startswith("not complete")]
        lasts = not any(tuple(x["pos"]) == pos_of(pos) for x in rep["left"])
        res.append(f"{H:.0f}:{'LASTS' if not bad and lasts else ('fits' if not bad else bad[0][:150])}")
        H += st
    print(f"spare {spn}: " + " | ".join(res), flush=True)
