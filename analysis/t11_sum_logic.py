"""T11 (Dev 2): markdown table of 8 conductor logic-only seeds (mission.tools.t10_conductor_fast JSON outputs seed_N.json in a folder). Usage: python analysis/t11_sum_logic.py runs/t11/logic50"""
import json, sys, glob, os
d = sys.argv[1]
print("| seed | closest pair m | breach samples | radio cut samples | fence out | flights over 1,050 s | longest sortie s | jobs | handovers done | jobs late | cert_lost | all landed | tick p99 ms |")
print("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
for s in range(1, 9):
    p = os.path.join(d, f"seed_{s}.json")
    try:
        r = json.loads([l for l in open(p) if l.startswith("{")][-1])
    except Exception as e:
        print(f"| {s} | not finished | | | | | | | | | | | |"); continue
    print(f"| {s} | {r['min_sep_m']} | {r['breach_samples']} | {r['radio_cut_samples']} | {r['fence_out_samples']} | {len(r['over_limit'])} | {r['longest_sortie_s']} | {r['jobs']} | {r['handovers_done']} | {r['jobs_late']} | {r['cert_lost']} | {'yes' if r['all_down'] else 'no'} | {r['tick_ms_p99']} |")
