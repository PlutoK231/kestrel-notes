#!/usr/bin/env python3
"""
t9_design.py - D66 / T9 Review 11: the DESIGNED swap schedule, checked by the planner.

The Developer writes the schedule in a small YAML file (the design): which position is relieved when
(and, if it matters, by which drone). This tool builds exactly that with the planner's own flights
and checks (SwapPlanner.schedule_design: no shifting, no search), names the check that fails for the
first handover that does not fit, and - once every handover is placed and every position lasts to
its end landing - runs full_check(), saves the schedule file and rebuilds it independently
(verify_saved). The design is changed by hand and run again until everything passes.

    design file (runs/swap_plans/design/<name>.yaml):
        name: d01
        spares: 11                      # rotation spares (fleet = 13 + spares)
        margin: 4                       # swaps.sep_margin_m
        set: ["geofence.v.edge_half_width_m=120", ...]
        note: why this rhythm, order and pad pattern
        rows:                           # in time order: [position, handover time s, optional spare]
          - [R0, 560]
          - [S8, 600, ardupilot_iris_gimbal_14]

    bash tools/t9loop/py.sh mission/tools/t9_design.py runs/swap_plans/design/d01.yaml
    ... --scan S3 600 760 4      which handover times would fit for lane 3 after the rows (a design aid)
    ... --upto 12                only the first 12 rows

Positions: R0-R3 = relay 0-3, S0-S8 = lane 0-8.
"""
import argparse
import json
import os
import sys
import time

import yaml

from mission.run import apply_overrides
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import kit_manifest
from mission.swap_plan import end_plan_record


def pos_of(s):
    return ("relay" if s[0].upper() == "R" else "surveyor", int(s[1:]))


def name_of(p):
    return ("R" if p[0] == "relay" else "S") + str(p[1])


def build(design, n_extra_set=()):
    """(planner, spares dict, cfg, params, manifest, base data) for a design, built as the search's _attempt."""
    from mission.mission_plan import _kit_grid, plan_mission
    from mission.swap_plan import SwapPlanner
    from mission.swaps import apply_inflight_layers
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    apply_overrides(cfg, list(design.get("set") or []) + list(n_extra_set))
    if design.get("margin") is not None:
        cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=float(design["margin"]))
    apply_inflight_layers(cfg)
    params = load_params(cfg["params_file"])
    man = kit_manifest(24)
    plan = plan_mission(cfg, params, man)
    tl = plan.sorties["timeline"]
    takeoff = {n: t for n, t in tl["s1"]["takeoff_rel"].items()}
    t0 = tl["s1"]["start_rel"]
    sw = cfg.get("swaps", {})
    end_t = float(cfg["mission"]["last_marker_s"]) + float(sw.get("plan_end_cycles", 1)) * tl["cycle_s"]
    roster = {"surveyor": {}, "relay": {}}
    for n, (k, i) in plan.roles.items():
        roster[k][i] = n
    used = set(plan.roles)
    rot = [v for v in man["vehicles"] if v["name"] in plan.spares] + \
        [v for v in man["vehicles"] if v["name"] not in used and v["name"] not in plan.spares]
    rot = rot[:int(design.get("spares", 11))]
    spares = {v["name"]: ("surveyor", tuple(float(c) for c in v["spawn"]["enu"][:2])) for v in rot}
    sp = SwapPlanner(plan, cfg, params, roster, takeoff, spares, t0, end_t, _kit_grid(man),
                     busy_until=max(takeoff.values()) + float(sw.get("after_launch_s", 30.0)), failure_spares=[])
    base = {"spares": {n: list(p) for n, (_k, p) in spares.items()}, "t0": t0, "end_t": end_t, "takeoff": takeoff}
    return sp, spares, cfg, params, man, base


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design")
    ap.add_argument("--scan", nargs=4, metavar=("POS", "LO", "HI", "STEP"))
    ap.add_argument("--upto", type=int, default=None)
    ap.add_argument("--snap", type=float, default=None,
                    help="design aid: move a handover that does not fit to the nearest fitting time within +-SNAP s "
                         "(3 s steps); the times it prints go into the design file by hand")
    ap.add_argument("--pads", action="store_true",
                    help="design aid: print the pad timetable (every booked take-off and landing, in time order)")
    ap.add_argument("--info", action="store_true", help="print the positions' first deadlines and end needs, then stop")
    a = ap.parse_args()
    design = yaml.safe_load(open(a.design))
    t = time.time()
    sp, spares, cfg, params, man, base = build(design)
    if a.info:
        need = sp.end_need()
        print(f"t0 {sp.t0:.0f} s, mission end {sp.end_t:.0f} s, pass {sp.pass_s:.1f} s, cap {sp.sc.cap_s:.0f} s, "
              f"climb {sp.sc.climb} m/s, swap {sp.sc.swap_s:.0f} s, take-off to top {sp.takeoff_climb_s():.1f} s")
        for p in sp.rhythm_order():
            h = sp.roster[p[0]][p[1]]
            print(f"  {name_of(p)}: {h[-2:]:>2} took off {sp.takeoff[h]:5.0f}  first deadline {sp.deadline(p[0], p[1], sp.takeoff[h]):6.0f}  "
                  f"home {sp.home_time(p[0], p[1]):5.0f} s  end need {need[p]:6.0f} (a last drone must take off after "
                  f"{need[p] - sp.sc.cap_s:6.0f})")
        return 0
    # a row: [position, handover time, optional spare (or null), optional own window +-s for --snap (or null),
    #         optional landing pad [x, y] of the tired drone]
    def full(n):
        return n if n is None or str(n).startswith("ardupilot") else f"ardupilot_iris_gimbal_{n}"
    rows = [{"pos": pos_of(r[0]), "H": float(r[1]), **({"spare": full(r[2])} if len(r) > 2 and r[2] is not None else {}),
             **({"snap": float(r[3]) if len(r) > 3 and r[3] is not None else float(a.snap)} if a.snap else {}),
             **({"land_pad": r[4]} if len(r) > 4 and r[4] else {})}
            for r in (design.get("rows") or [])]
    if a.upto is not None:
        rows = rows[:a.upto]
    scan = (pos_of(a.scan[0]), float(a.scan[1]), float(a.scan[2]), float(a.scan[3])) if a.scan else None
    jobs, problems, rep = sp.schedule_design(rows, spares, scan=scan)
    print(f"design {design.get('name')}: {len(jobs)} of {len(rows)} handovers placed ({time.time() - t:.0f} s)")
    print(" #  pos  H      spare tired launch  land   ready  from pad        land pad        side  deadline  sep")
    for r in rep["rows"]:
        if r["placed"]:
            print(f"{r['num']:>2}  {name_of(r['pos']):<3} {r['H']:6.0f}  {r['spare'][-2:]:>3}  {r['tired'][-2:]:>3}  {r['launch_t']:6.0f} "
                  f"{r['land_t']:6.0f} {r['ready_t']:6.0f}  {str(r['pad_from']):<15} {str(r['land_pad']):<15} "
                  f"{r['side_m']:5.1f}/{r['side_deg']:<4} {r['deadline']:6.0f}  {r['sep_m']}")
        else:
            print(f" X  {name_of(r['pos']):<3} {r['H']:6.0f}  NOT PLACED (deadline {r['deadline']:.0f}): {r['why']}")
            for w in r.get("per_spare", []):
                print("       ", " | ".join(w)[:230])
    if rep["left"]:
        print("still need a relief: " + ", ".join(f"{name_of(x['pos'])} (by {x['deadline']:.0f}; lasts to {x['lasts_to']:.0f}, "
                                                  f"needs {x['needs']:.0f})" for x in rep["left"]))
    print("spares ready again: " + ", ".join(f"{n[-2:]}:{'fresh' if v is None else int(v)}" for n, v in sorted(
        rep["pool"].items(), key=lambda kv: (kv[1] is not None, kv[1] or 0))))
    if scan:
        s = rep.get("scan")
        if s:
            good = [f"{h:.0f}" for h, spn, _w in s["times"] if spn]
            print(f"scan {a.scan[0]} (deadline {s['deadline']:.0f}): fits at {' '.join(good) or 'NONE'}")
            import collections
            bad = collections.Counter(w.split("(")[0][:60] for _h, spn, w in s["times"] if not spn)
            print("   misses: " + "; ".join(f"{k} x{v}" for k, v in bad.most_common(5)))
            for h, spn, w in s["times"]:
                if not spn:
                    print(f"     {h:.0f}: {w[:150]}")
    if a.pads:
        # the pad area's timetable: two pad events may overlap only on pads >= pad_sep_m (24 m) apart
        print("pad timetable (from, to, pad, drone, what):")
        for q, a0, b0, n, w in sorted(sp.last_ops, key=lambda o: o[1]):
            if b0 > sp.t0:
                print(f"   {a0:7.1f} {b0:7.1f}  ({q[0]:6.1f}, {q[1]:5.1f})  {n[-2:]:>2}  {w}")
    if a.snap:
        print("rows as placed: " + ", ".join(f"[{name_of(r['pos'])}, {r['H']:.0f}]" for r in rep["rows"] if r["placed"]))
    if problems or not rep["complete"] or a.upto is not None or scan or a.snap:
        for p in problems:
            print("PROBLEM:", p)
        return 1
    checks = sp.full_check(jobs)
    ok = all(v["pass"] for v in checks.values())
    print("full_check: " + ", ".join(f"{k} {'ok' if v['pass'] else 'FAIL'}" for k, v in checks.items()))
    for k, v in checks.items():
        if not v["pass"]:
            print("  FAIL", k, json.dumps(v, default=str)[:600])
    sw = cfg["swaps"]
    data = dict(base, jobs=[j.row() for j in jobs], checks=checks, n_spares=len(spares), gap_s=0, seed=0, tried=[],
                design={"name": design.get("name"), "note": design.get("note"), "rows": design.get("rows"),
                        "file": a.design},
                sep_margin_m=float(sw.get("sep_margin_m", 3.0)), ride_slack_s=float(sw.get("ride_slack_s", 0.0)),
                home_extra_s=float((sw.get("timing") or {}).get("home_extra_s", 0.0)),
                column_ops=bool((sw.get("timing") or {}).get("column_ops", False)),
                swap_s=float(sw.get("swap_s") or cfg["mission"]["swap_s"]),
                climb_mps=float(sw.get("climb_mps") or cfg["mission"]["climb_mps"]),
                takeoff_overhead_s=sw.get("takeoff_overhead_s"), end_plan=end_plan_record(cfg))
    out = os.path.splitext(a.design)[0] + ".json"
    json.dump(data, open(out, "w"), indent=1, default=str)
    if ok:
        from mission.swap_plan import verify_saved
        ver = verify_saved(json.load(open(out)), cfg, params, man)
        data["verify"] = ver
        json.dump(data, open(out, "w"), indent=1, default=str)
        print("verify (independent rebuild): " + ", ".join(f"{k} {'ok' if v.get('pass') else 'FAIL'}" for k, v in ver.items()))
        for k, v in ver.items():
            if not v.get("pass"):
                print("  FAIL", k, json.dumps(v, default=str)[:600])
        ok = all(v.get("pass") for v in ver.values())
    print(f"{'PASS' if ok else 'NOT PASSING'}: schedule file {out}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
