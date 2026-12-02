#!/usr/bin/env python3
"""
t7r2_table.py - one Markdown table row per T7r2 run folder (dry runs and lab runs), from each
run's t7r2_check.json (written by analysis/t7r2_check.py at the end of every run).

    python3 -m analysis.t7r2_table runs/*T7r2_dry*
"""

import json
import os
import sys

from analysis.t7r2_check import check_run

COLS = ["separation", "geofence", "speed_cmd", "connectivity", "battery", "hops", "pads", "landed",
        "sweep_window", "ended", "team_log"]


def row(run_dir):
    path = os.path.join(run_dir, "t7r2_check.json")
    res = json.load(open(path)) if os.path.exists(path) else check_run(run_dir)
    c = res["checks"]
    summ = json.load(open(os.path.join(run_dir, "summary.json")))
    sep = c["separation"]["airborne_min_m"]
    hops = c["hops"]
    end = c["ended"].get("mission_end") or {}
    kills = ", ".join(f"{n[-2:].strip('_')}@{k['t']:.0f}" for n, k in (res.get("kills") or {}).items()) or "-"
    joins = len(res.get("replacements") or [])
    lost = len(res.get("losses") or [])
    return (f"| {res['run'].replace('mpstme_skyquest_', '')} | {'PASS' if res['pass'] else 'FAIL'} | "
            f"{sep:.1f} | {c['speed_cmd']['max_commanded_mps']:.2f} | "
            f"{min(v for v in c['connectivity']['share'].values() if v is not None):.4f} | "
            f"{c['battery']['longest_sortie_s']} | {c['battery']['lowest_battery_pct']:.0f} | "
            f"{hops['max_hop_no_failure_m']:.1f} / {hops['max_hop_with_failure_m']:.1f} | "
            f"{len(c['pads']['clashes'])} | {kills} | {lost} | {joins} | "
            f"{end.get('reason', '-')} @ {end.get('t', 0):.0f} | "
            f"{', '.join(k for k in COLS if not c.get(k, {}).get('pass', True)) or '-'} |")


HEADER = ("| run | result | min airborne sep m | max cmd m/s | min connectivity | longest sortie s | "
          "lowest battery % | max hop m (no failure / failure) | pad clashes | kills (drone@t) | lost | "
          "replaced mid-sweep | mission end | failed checks |\n"
          "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")

if __name__ == "__main__":
    print(HEADER)
    for d in sys.argv[1:]:
        if os.path.isdir(d):
            try:
                print(row(d))
            except Exception as exc:          # an unfinished run
                print(f"| {os.path.basename(d)} | ERROR {exc!r} |")
