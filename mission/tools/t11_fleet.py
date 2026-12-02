#!/usr/bin/env python3
"""
t11_fleet.py - T11 part B item 5 (Dev 2): the fleet arithmetic for the 1 km world.

For each work height (default 25 / 30 / 35 m) and R_COMM (default from test/params.yaml) it builds
the real planner and conductor (the same code the mission runs) on the 1 km manifest and reports:

  lanes, relays (column layout found, or D50's chain), working drones, spares on 24 pads;
  IN-FLIGHT: the handovers the live job layer will need, from its own rules (deadline = take-off +
  cap - worst trip home - reserve; handover planned slack_s before; a spare lifts lead s before),
  played forward with the spares there are: a tired drone is back in the pool after its trip home
  + the pad battery swap (swaps.swap_s) + the prepare lead. Reported: handovers, peak spares in use,
  how late the worst lift would be for want of a spare, and so whether the plan fits on 24 pads;
  TWO SORTIES (D49): the planner's own sortie timeline (when the line forms, how long each sortie
  may sweep, whether sortie 2 reaches the end) and its verdict.

The play-forward is an estimate (perfect flights, no refusals); the conductor's logic-only runs
(mission.tools.t10_conductor_fast) are the measurement.

    python -m mission.tools.t11_fleet [--alts 25 30 35] [--rcomm 100] [--json out.json]
"""
import argparse
import copy
import json
import math

from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import MANIFEST_1KM, kit_manifest


def layer_set(h, cfg, gap=24.0):
    """Two transit layers for work height h (T11 item 4): both above (h + gap, h + 2 gap), one on
    each side, or both below, whichever fits in [layers.min_m, geofence.z_max]. Returns (lo, hi,
    note); note is set when none fits (then both above, over z_max, only to count the fleet)."""
    zmin, zmax = float(cfg["layers"]["min_m"]), float(cfg["geofence"]["z_max"])
    for lo, hi in ((h + gap, h + 2 * gap), (h - gap, h + gap), (h - 2 * gap, h - gap)):
        if lo >= zmin - 1e-9 and hi <= zmax + 1e-9:
            return lo, hi, None
    return h + gap, h + 2 * gap, f"no three layers {gap:g} m apart fit in {zmin:g}-{zmax:g} m with work at {h:g} m"


def build(h, r_comm=None, sets=()):
    from mission.conductor import Conductor
    from mission.conductor.geometry import build_planner
    from mission.run import apply_overrides
    cfg = load_config(manifest=MANIFEST_1KM)
    cfg["layers"]["work_m"] = float(h)
    lo, hi, note = layer_set(h, cfg)
    cfg["layers"]["transit_m"] = [lo, hi]
    if note:
        cfg["geofence"]["z_max"] = max(float(cfg["geofence"]["z_max"]), hi)   # only to count the fleet
    from mission.world import apply_layers
    apply_layers(cfg)
    cfg["mission"]["refuse_bad_plan"] = False
    apply_overrides(cfg, list(sets))
    params = load_params(cfg["params_file"])
    if r_comm:
        params["R_COMM"] = float(r_comm)
    man = kit_manifest(24, MANIFEST_1KM)
    sp, spares, cfg2 = build_planner(cfg, params, man)
    c = Conductor(sp, spares, cfg2, params, man, log=None)
    return c, cfg2, params, man


def play_forward(c, cfg):
    """The job layer's handovers with the spares there are (see the module docstring)."""
    sc, cc = c.sc, cfg["conductor"]
    slack, gap = float(cc["slack_s"]), float(cc["gap_s"])
    prep = float(cc["prep_lead_s"])
    swap_s = float(sc.swap_s)
    spares = [n for n, s in c.state.items() if s == "ground"]
    pool = sorted([c.t_start - 1.0] * len(spares))          # when each spare is ready (sim s)
    jobs = []
    for pos, h in c.holder.items():
        t_off = c.takeoff[h]
        home = c.sp.home_time(*pos)
        lead = c.lead(pos)
        dl = t_off + sc.cap_s - home - sc.reserve_s
        while t_off + sc.cap_s < c.need[pos]:
            jobs.append(dict(pos=pos, H=dl - slack, deadline=dl, lead=lead, home=home))
            t_off = dl - slack - lead
            dl = t_off + sc.cap_s - home - sc.reserve_s
    jobs.sort(key=lambda j: j["H"])
    last_lift, worst_late, late_n, in_use, peak = -math.inf, 0.0, 0, [], 0
    for j in jobs:
        lift = max(j["H"] - j["lead"], last_lift + gap)
        k = min(range(len(pool)), key=lambda i: pool[i]) if pool else None
        if k is None:
            return dict(handovers=len(jobs), error="no spares at all")
        ready = pool[k] + prep
        late = max(0.0, ready - lift)
        lift += late
        last_lift = lift
        H = lift + j["lead"]
        if H > j["deadline"]:
            late_n += 1
            worst_late = max(worst_late, H - j["deadline"])
        # the tired drone flies home and is a spare again after the battery swap
        pool[k] = H + j["home"] + swap_s
        in_use = [t for t in in_use if t > lift] + [pool[k]]
        peak = max(peak, len(in_use))
    return dict(handovers=len(jobs), lifts_late=late_n, worst_late_s=round(worst_late), peak_spares=peak,
                first_H=round(jobs[0]["H"]) if jobs else None, last_H=round(jobs[-1]["H"]) if jobs else None)


def row(h, r_comm=None, sets=()):
    c, cfg, params, man = build(h, r_comm, sets)
    note = layer_set(h, load_config(manifest=MANIFEST_1KM))[2]
    plan = c.sp.plan
    tl = plan.sorties["timeline"]
    lanes = len(plan.lane_x)
    relays = len(c.sp.roster["relay"])
    working = lanes + relays
    pf = play_forward(c, cfg)
    cf = cfg["conductor"].get("columns_found") or {}
    two = [p for p in tl.get("problems", [])]
    return dict(h=h, R_COMM=params["R_COMM"], layers=[cfg["survey_alt_m"], cfg["transit_out_alt_m"], cfg["transit_back_alt_m"]],
                layers_note=note,
                lanes=lanes, spacing_m=round(plan.info["spacing_m"], 1), relays=relays,
                relay_layout=cfg["conductor"]["relays"], columns_slack_m=cf.get("slack"),
                working=working, spares=sum(1 for s in c.state.values() if s == "ground"), pads=len(man["vehicles"]),
                line_formed_s=round(c.t_start), mission_end_s=round(c.t_end),
                inflight=pf, inflight_fits=(pf.get("lifts_late") == 0 and "error" not in pf),
                two_sortie_ok=not two, two_sortie_problems=two,
                s1_sweep_s=tl["s1"].get("sweep_end_rel"), cap_s=tl.get("cap_s"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--alts", nargs="*", type=float, default=[25, 30, 35])
    ap.add_argument("--rcomm", nargs="*", type=float, default=[None])
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    rows = []
    for rc in a.rcomm:
        for h in a.alts:
            try:
                r = row(h, rc, a.set)
            except Exception as e:                         # a world / parameter set with no plan
                r = dict(h=h, R_COMM=rc, error=f"{type(e).__name__}: {str(e)[:300]}")
            rows.append(r)
            print(json.dumps(r, default=str), flush=True)
    if a.json:
        json.dump(rows, open(a.json, "w"), indent=1, default=str)


if __name__ == "__main__":
    main()
