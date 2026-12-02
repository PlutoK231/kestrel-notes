"""Summarise schedule searches (runs/swap_plans/<name>/search.tsv).

Usage: python tools/t9loop/search_tally.py <name> [<name> ...]
Prints, per search: how many variants, how many complete, the best job counts,
and the most common reasons the search stopped (numbers blanked so similar
reasons group together).
"""
import collections
import re
import sys

for name in sys.argv[1:]:
    rows = [l.rstrip('\n').split('\t') for l in open(f'runs/swap_plans/{name}/search.tsv')]
    jobs = collections.Counter(int(r[4]) for r in rows)
    reasons = collections.Counter(re.sub(r'[0-9.]+', 'N', r[-1].split(' (')[0]) for r in rows)
    print('==', name, len(rows), 'rows; complete', sum(r[3] == 'True' for r in rows))
    print('  jobs (count: variants), best 6:', sorted(jobs.items())[-6:])
    for k, v in reasons.most_common(8):
        print('  ', v, k[:160])
