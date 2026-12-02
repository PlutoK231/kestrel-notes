"""Summarise one or more schedule searches (runs/swap_plans/<name>/search.tsv).

Usage: python tools/t9loop/search_summary.py rev2_nc rev2_nd

Prints, per search: how many schedules came out complete, how many handovers each
attempt got through, and the most common reasons the attempts stopped (numbers
replaced by N so similar reasons group together).
"""
import collections
import re
import sys

for name in sys.argv[1:]:
    path = f"runs/swap_plans/{name}/search.tsv"
    rows = [l.rstrip("\n").split("\t") for l in open(path) if l.strip()]
    print("==", name, len(rows), "rows; complete:", dict(collections.Counter(r[3] for r in rows)))
    print("  handovers reached:", sorted(int(r[4]) for r in rows))
    reasons = collections.Counter(re.sub(r"\d+(\.\d+)?", "N", r[-1])[:95] for r in rows)
    for text, count in reasons.most_common(14):
        print(f"  {count:3d} {text}")
