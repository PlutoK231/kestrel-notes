"""Print the best complete schedule of a search (T9 loop helper), or nothing if there is none.

Usage: python3 tools/t9loop/pick_plan.py runs/swap_plans/<search>

Best = complete (ok True) AND independently rebuilt (verify True); then the largest rebuilt
separation, then the smallest pad use. Prints the ok_*.json path (only if the file exists).
"""
import os
import sys

d = sys.argv[1]
rows = []
for line in open(os.path.join(d, "search.tsv")):
    c = line.rstrip("\n").split("\t")
    if len(c) < 9 or c[3] != "True" or c[7] != "True":
        continue
    try:
        sep, pad = float(c[8]), float(c[6])
    except ValueError:
        continue
    path = os.path.join(d, "ok_%s_%d_%s.json" % (c[0], int(float(c[1])), c[2]))
    if os.path.exists(path):
        rows.append((-sep, pad, path))
if rows:
    print(sorted(rows)[0][2])
