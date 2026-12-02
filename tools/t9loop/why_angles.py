#!/usr/bin/env python3
"""why_angles.py - summarise a t9_why trace: for one handover (kind, pos), per tried time, how
many spares failed for which reason at each side/angle ("+0", "-90", ...).

    python3 tools/t9loop/why_angles.py runs/t9loop/why/lb_s2.txt relay 3 [max_rows]

Diagnostics only (reads the planner's own trace; no simulator, no ground truth)."""
import ast
import re
import sys
from collections import Counter


def main():
    path, kind, pos = sys.argv[1], sys.argv[2], int(sys.argv[3])
    rows = int(sys.argv[4]) if len(sys.argv) > 4 else 60
    head = "  try1 ('%s', %d) " % (kind, pos)
    n = 0
    for line in open(path):
        if not line.startswith(head):
            continue
        rest = line[len(head):]
        t = rest.split()[0]
        k = rest.find(" [")
        try:
            whys = ast.literal_eval(rest[k + 1:].strip()) if k >= 0 else []
        except (ValueError, SyntaxError):
            whys = []
        c = Counter()
        for tag, why in whys:
            ang = tag.split("@")[1] if "@" in tag else "?"
            short = re.sub(r"\(.*", "", why).strip()[:28]
            c[(ang, short)] += 1
        by = {}
        for (ang, why), m in sorted(c.items()):
            by.setdefault(ang, []).append("%s x%d" % (why, m))
        print(t, " | ".join("%s: %s" % (a, ", ".join(v)) for a, v in sorted(by.items())))
        n += 1
        if n >= rows:
            break


if __name__ == "__main__":
    main()
