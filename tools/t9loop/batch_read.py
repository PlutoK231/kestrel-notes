# batch_read.py - one block per run of a dry batch: every failed check in short (closest pair, each breach episode with its
# COMMAND / PHYSICS tag, geofence by drone, worst radio hop, long sorties, coverage). Reads only the finished runs' t9_check.json
# (after the run). Usage: bash tools/t9loop/py.sh tools/t9loop/batch_read.py <batch>
import json, sys, glob, collections, re
b = sys.argv[1]
for p in sorted(glob.glob(f'runs/t9_batches/{b}/s*/t9_check.json'), key=lambda s: int(re.search(r'/s(\d+)/', s).group(1))):
    d = json.load(open(p)); c = d['checks']; lab = p.split('/')[-2]
    print('==', lab, 'landed', c['landed']['pass'], 'off_pad', len(c['landed'].get('off_pad', [])), 'handovers', json.dumps(c.get('handovers'))[:80])
    s = c['separation']; print('  sep', s['pass'], s.get('airborne_min_m'), round(s.get('at') or 0), [x[-2:] for x in s.get('pair', [])])
    bt = c.get('breach_tags') or d.get('breach_tags') or {}
    rows = bt.get("episodes") or []
    for r in rows[:12]:
        print('     ', json.dumps(r)[:300])
    if not rows: print('     tags keys', list(bt.keys())[:8], json.dumps(bt)[:300])
    g = c['geofence'].get('outside', []); by = collections.defaultdict(list)
    for dr, t, m in g: by[(dr[-2:], 'z' if ': z' in m else 'xy')].append((t, m))
    print('  geofence', {k: (len(v), round(v[0][0]), v[-1][1][18:60]) for k, v in by.items()})
    h = c['hops']; print('  hops', h['pass'], h.get('max_hop_no_failure_m'), h.get('at'))
    ba = c['battery']; print('  battery', ba['pass'], [(x[0][-2:], str(x[1])[:6], str(x[2])[:6]) for x in ba.get('too_long', [])])
    co = c['coverage']; print('  coverage', co['pass'], co.get('longest_gap_s'), 'lane', co.get('lane'), co.get('from_t'))
    cn = c['connectivity']; print('  conn min share', min(cn['share'].values()), 'pads', c['pads']['pass'], 'pad_use', c['pad_use']['pass'], 'speed', c['speed_cmd']['pass'])
