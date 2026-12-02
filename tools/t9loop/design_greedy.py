"""design_greedy.py - a DESIGN AID for mission/tools/t9_design.py (no mission code, not a plan search).

Places positions one after another, each at the FIRST handover time the planner accepts after the
rows already placed (it calls t9_design.py --scan), and saves the growing design file. The Developer
still chooses the order and the time window of every position (Review 11: the design is made by
hand); this only saves typing the scans one by one.

    python3 tools/t9loop/design_greedy.py base.yaml out.yaml STEP POS:LO:HI ... (or POS@H for a fixed time)

base.yaml is a design file (rows already in it are kept first). Prints each choice, then the design
tool's full table for out.yaml. Stops at the first position that fits nowhere in its window.
"""
import re
import subprocess
import sys

import yaml

base, out, step, *specs = sys.argv[1:]
d = yaml.safe_load(open(base))
rows = list(d.get('rows') or [])


def run(extra):
    """Save the design with the rows so far and run the design tool on it (extra = its options)."""
    d['rows'] = rows
    yaml.safe_dump(d, open(out, 'w'), sort_keys=False, default_flow_style=None, width=120)
    r = subprocess.run(['bash', 'tools/t9loop/py.sh', 'mission/tools/t9_design.py', out] + extra,
                       capture_output=True, text=True)
    return r.stdout + r.stderr


for s in specs:
    if '@' in s:                                   # a fixed time chosen by hand
        p, h = s.split('@')
        rows.append([p, float(h)])
        print(s, 'fixed', flush=True)
        continue
    p, lo, hi = s.split(':')                       # the first time in [lo, hi] that fits
    txt = run(['--scan', p, lo, hi, step])
    m = re.search(r'^scan .*fits at (.*)$', txt, re.M)
    fits = [f for f in (m.group(1).split() if m else []) if f != 'NONE']
    if not fits:
        print(s, 'NO FIT', flush=True)
        for line in txt.splitlines():
            if line.startswith(('PROBLEM', ' X', 'design')):
                print('   ', line)
        break
    rows.append([p, float(fits[0])])
    print(s, '->', fits[0], ' (fits:', ' '.join(fits[:12]), ')', flush=True)
print(''.join(line + '\n' for line in run([]).splitlines() if not line.startswith('config override')))
