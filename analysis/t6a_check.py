#!/usr/bin/env python3
"""
t6a_check.py - check a T6a mission run against the task's acceptance list.
Analysis only: run AFTER the run (and after tools/sim_down.sh for a flight).

    python3 -m analysis.t6a_check runs/<our run> [uavsim/uavsim_runs/<kit run>]

Positions: from the KIT's pose log (10 Hz) if its folder is given (simulator flights),
otherwise from our telemetry.csv (dry runs: fake drones, positions are exact).
  * closest approach of airborne pairs (inside the apron zone / elsewhere) and of an
    airborne drone to a parked one (apron zone); geofence; end position vs own pad;
  * sorties (first airborne -> touch-down) vs the cap; launch and landing durations;
  * connectivity from each take-off to its landing (summary.json, from links);
  * START / RECALL / HOME reaching every drone; radio ticks per sim s in every phase;
  * kit-log max speed (flights).
Writes t6a_check.json into our run folder and prints it.
"""

import csv
import json
import math
import os
import sys
from collections import defaultdict

from mission.logs import open_table
from mission.mission_plan import MissionPlan  # noqa: F401  (documentation)
from mission.safety import Geofence, fence_from_config
from mission.settings import load_config, load_params


def tracks_from_telemetry(run_dir):
    out = defaultdict(list)
    with open_table(run_dir, "telemetry") as f:
        for r in csv.DictReader(f):
            out[r["drone"]].append((float(r["t_common_s"]), float(r["x"]), float(r["y"]), float(r["z"])))
    return out


def main(run_dir, kit_dir=None):
    cfg = load_config()
    params = load_params(cfg["params_file"])
    m = cfg["mission"]
    plan = json.load(open(os.path.join(run_dir, "plan.json")))
    summary = json.load(open(os.path.join(run_dir, "summary.json")))
    evs = [json.loads(line) for line in open(os.path.join(run_dir, "events.jsonl"))]
    manifest = json.load(open(os.path.join(run_dir, "manifest.json")))
    used = list(plan["roles"])
    pads = {v["name"]: v["spawn"]["enu"][:2] for v in manifest["vehicles"] if v["name"] in used}
    px = [p[0] for p in pads.values()]
    py = [p[1] for p in pads.values()]
    box = (min(px) - m["apron_margin_m"], max(px) + m["apron_margin_m"],
           min(py) - m["apron_margin_m"], max(py) + m["apron_margin_m"])

    def apron(p):
        return box[0] <= p[0] <= box[1] and box[2] <= p[1] <= box[3] and p[2] < m["apron_top_m"]

    speed = None
    if kit_dir:
        from analysis.speed_check import read_kit_bag, summarise as speed_summary
        tracks = {k: v for k, v in read_kit_bag(kit_dir).items() if k in used}
        speed = speed_summary(tracks, 0.1)
        source = "kit pose log (10 Hz)"
    else:
        tracks = {k: v for k, v in tracks_from_telemetry(run_dir).items() if k in used}
        source = "our telemetry.csv (dry run)"
    air = cfg["fleet"]["airborne_above_m"]
    at = defaultdict(dict)
    for n, tr in tracks.items():
        for t, x, y, z in tr:
            at[round(t, 1)][n] = (x, y, z)
    best = {"airborne_pair_apron_zone": (math.inf, None, None), "airborne_pair_elsewhere": (math.inf, None, None),
            "airborne_to_parked": (math.inf, None, None)}
    below = {"airborne_pairs_below_R_SAFE": 0, "parked_pairs_below_parked_min": 0}
    for t, ps in at.items():
        names = list(ps)
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                a, b = ps[names[i]], ps[names[j]]
                ua, ub = a[2] > air, b[2] > air
                if not (ua or ub):
                    continue
                d = math.dist(a, b)
                if ua and ub:
                    key = "airborne_pair_apron_zone" if apron(a) and apron(b) else "airborne_pair_elsewhere"
                    below["airborne_pairs_below_R_SAFE"] += int(d < params["R_SAFE"])
                else:
                    key = "airborne_to_parked"
                    below["parked_pairs_below_parked_min"] += int(d < m["parked_min_m"])
                if d < best[key][0]:
                    best[key] = (d, t, (names[i], names[j]))
    fence = fence_from_config(cfg)
    breaches = [(n, t) for n, tr in tracks.items() for t, x, y, z in tr if z > air and fence.violation(x, y, z)]
    sorties, ends = {}, {}
    for n, tr in tracks.items():
        up = [t for t, _x, _y, z in tr if z > air]
        if up:
            sorties[n] = round(up[-1] - up[0], 1)
        ends[n] = round(math.dist(tr[-1][1:3], pads[n]), 3)
    cap = plan["sortie_cap_s"]
    received = {k: {e["node"]: e["t_common_s"] for e in evs if e["kind"] == k}
                for k in ("start_received", "recall_received", "home_received")}
    loop = defaultdict(list)
    for e in evs:
        if e["kind"] == "loop_rate":
            loop[e["gcs_phase"]].append(e["radio_ticks_per_sim_s"])
    holds = [e for e in evs if e["kind"] == "safety_hold"]
    result = {
        "positions_from": source, "flying": len(used),
        "plan": {k: plan[k] for k in ("surveyors", "relays", "flying", "extent", "launch_groups",
                                     "sweep_end_after_first_takeoff_s", "sortie_cap_s")},
        "closest_m": {k: {"metres": round(v[0], 3) if v[1] is not None else None, "t": v[1], "pair": v[2]}
                      for k, v in best.items()},
        **below,
        "geofence_breaches": len(breaches),
        "end_distance_from_own_pad_m": ends,
        "all_landed_on_own_pad": all(v <= 1.0 for v in ends.values()),
        "sortie_s": sorties, "max_sortie_s": max(sorties.values()) if sorties else None, "sortie_cap_s": cap,
        "all_sorties_within_cap": all(v <= cap for v in sorties.values()),
        "launch_duration_s": summary.get("launch_duration_s"),
        "landing_duration_s_after_recall": summary.get("landing_duration_s"),
        "end_reason": summary.get("end_reason"), "gcs_times": summary.get("gcs_times"),
        "connectivity_takeoff_to_landing": summary.get("connectivity_takeoff_to_landing"),
        "connectivity_all_100pct": all(v["share"] == 1.0 for v in summary.get("connectivity_takeoff_to_landing", {}).values()),
        "commands_reached": {k: {"count": len(v), "of": len(used) if k != "start_received" or v else 0}
                             for k, v in received.items()},
        "radio_ticks_per_sim_s_by_phase": {ph: {"windows": len(v), "min": min(v), "mean": round(sum(v) / len(v), 3)}
                                           for ph, v in loop.items()},
        "safety_holds": len(holds),
        "safety_holds_by_state": dict(sorted(defaultdict(int, {s: sum(1 for h in holds if h.get("state") == s)
                                                               for s in {h.get("state") for h in holds}}).items())),
        "markers_reported": summary.get("markers_reported"),
    }
    if speed:
        worst = max(v["over_0.1s"][k]["max_mps"] for v in speed.values() for k in ("horizontal", "3d"))
        result["kit_max_speed_0.1s_mps"] = worst
        result["speed_ok"] = worst <= cfg["speed_limit_mps"]
        result["speed_by_drone"] = {n: v["over_0.1s"]["horizontal"]["max_mps"] for n, v in speed.items()}
    with open(os.path.join(run_dir, "t6a_check.json"), "w") as f:
        json.dump(result, f, indent=1, default=str)
    print(json.dumps(result, indent=1, default=str))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
