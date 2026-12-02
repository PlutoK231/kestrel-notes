#!/usr/bin/env python3
"""
t5_check.py - check a T5 formation run against the task's acceptance list.
Analysis only: run AFTER the flight and AFTER tools/sim_down.sh.

    python3 -m analysis.t5_check runs/<our run> [uavsim/uavsim_runs/<team>_<time>]

From OUR run folder: connectivity (from links.csv), neighbour tables (D21), reports
per BER step, START/RECALL arrival, clock drift, hop lengths, both clocks on every row.
From the KIT's run folder (if given; its pose bag, true positions at 10 Hz): maximum
speed per drone (analysis/speed_check.py), minimum separation between airborne drones,
geofence, where each drone ended up.
Writes t5_check.json into our run folder and prints it.
"""

import csv
import json
import math
import os
import sys
from collections import defaultdict

from mission.agents.base import FORMED_STATES, ON_STATION_STATES
from mission.logs import open_table, state_at
from mission.safety import Geofence, fence_from_config
from mission.settings import load_config, load_params


def read(run_dir, name):
    """Read a table by file name ('links.csv'); packets.csv may be packets.csv.gz."""
    with open_table(run_dir, name[:-len(".csv")]) as f:
        return list(csv.DictReader(f))


def events(run_dir):
    with open(os.path.join(run_dir, "events.jsonl")) as f:
        return [json.loads(line) for line in f]


def stats(v):
    return {"n": len(v), "min": round(min(v), 4), "mean": round(sum(v) / len(v), 4),
            "max": round(max(v), 4)} if v else None


def ber_steps(evs):
    """[(start time, ber)] from the radio_param events."""
    steps = [(e["t_common_s"], e["new"]) for e in evs if e["kind"] == "radio_param" and e["param"] == "ber"]
    return sorted(steps) or [(0.0, 0.0)]


def ber_at(steps, t):
    cur = steps[0][1]
    for t0, b in steps:
        if t >= t0:
            cur = b
    return cur


def connectivity_from_links(run_dir, tele, states=FORMED_STATES):
    """Share of the time in `states` that each drone had a chain of up links to the
    GCS, rebuilt from links.csv (not from connectivity.csv)."""
    by_t = defaultdict(list)
    for r in read(run_dir, "links.csv"):
        by_t[r["t_common_s"]].append(r)
    drones = sorted({r["drone"] for r in tele})
    out = {d: [0, 0] for d in drones}
    gaps = []
    for t, rows in sorted(by_t.items(), key=lambda kv: float(kv[0])):
        adj = defaultdict(set)
        for r in rows:
            if r["up"] == "1":
                adj[r["a"]].add(r["b"])
                adj[r["b"]].add(r["a"])
        seen, todo = {"GCS"}, ["GCS"]
        while todo:
            for m in adj[todo.pop()]:
                if m not in seen:
                    seen.add(m)
                    todo.append(m)
        for d in drones:
            if state_at(tele, d, float(t)) in states:
                out[d][1] += 1
                if d in seen:
                    out[d][0] += 1
                else:
                    gaps.append((float(t), d))
    return {d: {"samples": n, "share": round(ok / n, 4) if n else None} for d, (ok, n) in out.items()}, gaps[:20]


def tables_check(run_dir, tele, steps, states=FORMED_STATES):
    """D21: every observer's knowledge of every other drone while the OBSERVER is in
    `states` (the GCS: while any drone is)."""
    rows = read(run_dir, "tables.csv")
    drones = {r["drone"] for r in tele}
    per_step = defaultdict(lambda: {"entries": 0, "missing": 0, "age_le_0.5": 0, "stale": 0, "ages": [], "errors": []})
    for r in rows:
        t = float(r["t_common_s"])
        obs = r["observer"]
        if obs != "GCS" and state_at(tele, obs, t) not in states:
            continue
        if obs == "GCS" and not any(state_at(tele, d, t) in states for d in drones):
            continue
        s = per_step[ber_at(steps, t)]
        s["entries"] += 1
        if r["age_s"] == "":
            s["missing"] += 1
            continue
        age = float(r["age_s"])
        s["ages"].append(age)
        s["age_le_0.5"] += int(age <= 0.5)
        s["stale"] += int(r["stale"] == "1")
        s["errors"].append(float(r["error_m"]))
    out = {}
    for ber, s in sorted(per_step.items()):
        n = s["entries"]
        out[str(ber)] = {"entries": n, "missing": s["missing"],
                         "share_age_le_0.5s": round(s["age_le_0.5"] / n, 4) if n else None,
                         "share_stale_gt_1s": round(s["stale"] / n, 4) if n else None,
                         "age_s": stats(s["ages"]), "dead_reckoned_error_m": stats(s["errors"])}
    return out


def reports_check(run_dir, evs, steps):
    pois = {int(r["report_id"]): r for r in read(run_dir, "pois.csv")}
    sent = defaultdict(list)                       # report id -> [(t, msg_id)]
    for e in evs:
        if e["kind"] == "report_sent":
            sent[e["report_id"]].append((e["t_common_s"], e["msg_id"]))
    msg_ids = {m: rid for rid, lst in sent.items() for _t, m in lst}
    retx = defaultdict(int)
    frags = defaultdict(int)
    for r in read(run_dir, "packets.csv"):
        if r["type"] == "POI_REPORT" and r["msg_id"] in msg_ids:
            frags[msg_ids[r["msg_id"]]] += 1
            if int(r["attempt"]) > 1:
                retx[msg_ids[r["msg_id"]]] += 1
    table = defaultdict(lambda: {"sent": 0, "received": 0, "latency": [], "retransmissions": 0,
                                 "hop_transmissions": 0, "within_10s": 0, "resends": 0})
    for rid, lst in sorted(sent.items()):
        ber = ber_at(steps, lst[0][0])
        row = table[ber]
        row["sent"] += 1
        row["resends"] += len(lst) - 1
        row["retransmissions"] += retx[rid]
        row["hop_transmissions"] += frags[rid]
        if rid in pois:
            lat = float(pois[rid]["latency_s"])
            row["received"] += 1
            row["latency"].append(lat)
            row["within_10s"] += int(lat <= 10.0)
    return {str(b): {**{k: v for k, v in r.items() if k != "latency"}, "latency_s": stats(r["latency"])}
            for b, r in sorted(table.items())}


def clocks_check(run_dir, evs):
    offsets = {e["node"]: e["offset_s"] for e in evs if e["kind"] == "clock_offset"}
    by_drone = defaultdict(list)
    for r in read(run_dir, "clock.csv"):
        if r["common_minus_ref_s"] != "":
            by_drone[r["drone"]].append((float(r["t_common_s"]), float(r["common_minus_ref_s"])))
    out = {}
    for d, v in sorted(by_drone.items()):
        v.sort()
        vals = [x for _t, x in v]
        out[d] = {"offset_at_start_s": offsets.get(d), "common_minus_ref_s": stats(vals),
                  "first": round(vals[0], 4), "last": round(vals[-1], 4),
                  "drift_first_to_last_s": round(vals[-1] - vals[0], 4),
                  "spread_max_minus_min_s": round(max(vals) - min(vals), 4)}
    return out


def both_clocks_check(run_dir):
    """Every row of every CSV has our clock, and a GPS time (except before GPS had time)."""
    out = {}
    for name, tcol in (("telemetry.csv", "t_common_s"), ("links.csv", "t_common_s"),
                       ("connectivity.csv", "t_common_s"), ("packets.csv", "t_send_s"),
                       ("pois.csv", "receive_time_s"), ("tables.csv", "t_common_s"), ("clock.csv", "t_common_s")):
        rows = read(run_dir, name)
        out[name] = {"rows": len(rows), "missing_common": sum(1 for r in rows if r[tcol] == ""),
                     "missing_gps": sum(1 for r in rows if r["gps_time_s"] == "")}
    evs = events(run_dir)
    out["events.jsonl"] = {"rows": len(evs), "missing_common": sum(1 for e in evs if e["t_common_s"] is None),
                           "missing_gps": sum(1 for e in evs if e["gps_time_s"] is None)}
    return out


def kit_check(kit_dir, run_dir, cfg, params):
    from analysis.speed_check import read_kit_bag, summarise as speed_summary
    tracks = read_kit_bag(kit_dir)
    manifest = json.load(open(os.path.join(run_dir, "manifest.json")))
    names = [v["name"] for v in manifest["vehicles"]]
    pads = {v["name"]: v["spawn"]["enu"][:2] for v in manifest["vehicles"]}
    tracks = {k: v for k, v in tracks.items() if k in names}
    speed = speed_summary(tracks, 0.1)
    worst = max(v["over_0.1s"][k]["max_mps"] for v in speed.values() for k in ("horizontal", "3d"))
    # Separation between airborne drones at the same kit timestamps.
    air = cfg["fleet"]["airborne_above_m"]
    at = defaultdict(dict)
    for n, tr in tracks.items():
        for t, x, y, z in tr:
            at[round(t, 2)][n] = (x, y, z)
    best = (math.inf, None, None)
    for t, ps in at.items():
        up = [(n, p) for n, p in ps.items() if p[2] > air]
        for i in range(len(up)):
            for j in range(i + 1, len(up)):
                d = math.dist(up[i][1], up[j][1])
                if d < best[0]:
                    best = (d, t, (up[i][0], up[j][0]))
    fence = fence_from_config(cfg)
    breaches = [(n, t, fence.violation(x, y, z)) for n, tr in tracks.items() for t, x, y, z in tr
                if z > air and fence.violation(x, y, z)]
    ends = {n: {"final_xyz": [round(c, 3) for c in tr[-1][1:]],
                "distance_from_pad_m": round(math.dist(tr[-1][1:3], pads[n]), 3)} for n, tr in tracks.items()}
    return {"speed": speed, "max_speed_0.1s_mps": worst, "speed_limit_mps": cfg["speed_limit_mps"],
            "speed_ok": worst <= cfg["speed_limit_mps"],
            "min_airborne_separation_m": round(best[0], 3) if best[1] is not None else None,
            "min_separation_at_s": best[1], "min_separation_pair": best[2],
            "separation_ok": best[0] >= params["R_SAFE"], "geofence_breaches": len(breaches),
            "first_breaches": breaches[:5], "end_positions": ends}


def main(run_dir, kit_dir=None):
    cfg = load_config()
    params = load_params(cfg["params_file"])
    tele = read(run_dir, "telemetry.csv")
    evs = events(run_dir)
    steps = ber_steps(evs)
    conn, gaps = connectivity_from_links(run_dir, tele)
    conn_all, gaps_all = connectivity_from_links(run_dir, tele, ON_STATION_STATES)
    packets = read(run_dir, "packets.csv")
    delivered = [float(r["hop_dist_m"]) for r in packets if r["result"] == "delivered"]
    r_comm = params["R_COMM"]
    result = {
        "ber_steps": steps,
        "connectivity_from_start_from_links": conn, "connectivity_gaps_from_start": gaps,
        "connectivity_from_arrival_on_station": conn_all, "connectivity_gaps_from_arrival": gaps_all,
        "tables_d21_by_ber_from_start": tables_check(run_dir, tele, steps),
        "tables_d21_by_ber_from_arrival": tables_check(run_dir, tele, steps, ON_STATION_STATES),
        "reports_by_ber": reports_check(run_dir, evs, steps),
        "start_received": {e["node"]: e["t_common_s"] for e in evs if e["kind"] == "start_received"},
        "recall_received": {e["node"]: e["t_common_s"] for e in evs if e["kind"] == "recall_received"},
        "commands_sent": [(e["t_common_s"], e.get("cmd"), e.get("what"), e.get("to")) for e in evs
                          if e["kind"] == "command_sent"],
        "clocks": clocks_check(run_dir, evs),
        "both_clocks": both_clocks_check(run_dir),
        "hops": {"delivered_fragments": len(delivered), "longest_delivered_m": round(max(delivered), 3) if delivered else None,
                 "delivered_longer_than_r_comm": sum(1 for d in delivered if d > r_comm), "r_comm_m": r_comm},
    }
    if kit_dir:
        result["kit_log"] = kit_check(kit_dir, run_dir, cfg, params)
    with open(os.path.join(run_dir, "t5_check.json"), "w") as f:
        json.dump(result, f, indent=1, default=str)
    print(json.dumps(result, indent=1, default=str))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
