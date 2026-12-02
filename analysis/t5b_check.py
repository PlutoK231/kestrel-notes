#!/usr/bin/env python3
"""
t5b_check.py - check the T5b panel test flight against the task's acceptance list.
Analysis only: run AFTER the flight and AFTER tools/sim_down.sh.

    python3 -m analysis.t5b_check runs/<our run> uavsim/uavsim_runs/<team>_<time> [drive_log.json]

  * every panel change in events.jsonl with its sim time, and the per-fragment delivery
    ratio (packets.csv.gz) in the 30 sim s before and after it was applied;
  * Recall: pressed on the panel (sim time), RECALL flooded, received by each drone;
  * mission loop speed with the page open vs closed (the runner's 'loop_rate' events;
    open = the status was fetched at least about once per wall second, closed = no
    request at all; windows with a screenshot are left out);
  * packets.csv.gz: size on disk and uncompressed;
  * names: our run folder and the kit's run folder carry mpstme_skyquest;
  * plus T5's checks (analysis/t5_check.py): kit-log speed, separation, geofence, landing.
Writes t5b_check.json into our run folder and prints it.
"""

import bisect
import csv
import gzip
import json
import os
import sys
from collections import defaultdict

from analysis.t5_check import events, kit_check
from mission.logs import open_table
from mission.settings import load_config, load_params

WINDOW_S = 30.0


def delivery_windows(run_dir, changes):
    """For each applied change at time t: fragments sent in [t-30, t) and [t, t+30) and
    the share delivered (all types, and heartbeats only)."""
    times = sorted(c["t"] for c in changes)
    edges = sorted({x for t in times for x in (t - WINDOW_S, t, t + WINDOW_S)})
    # count per interval between consecutive edges
    counts = defaultdict(lambda: [0, 0, 0, 0])      # interval index -> [sent, ok, hb sent, hb ok]
    with open_table(run_dir, "packets") as f:
        for r in csv.DictReader(f):
            t = float(r["t_send_s"])
            i = bisect.bisect_right(edges, t) - 1
            if i < 0 or i >= len(edges) - 1:
                continue
            c = counts[i]
            ok = r["result"] == "delivered"
            c[0] += 1
            c[1] += ok
            if r["type"] == "HEARTBEAT":
                c[2] += 1
                c[3] += ok

    def window(a, b):
        tot = [0, 0, 0, 0]
        for i in range(edges.index(a), edges.index(b)):
            tot = [x + y for x, y in zip(tot, counts[i])]
        return {"fragments": tot[0], "delivered_share": round(tot[1] / tot[0], 4) if tot[0] else None,
                "heartbeat_fragments": tot[2], "heartbeat_delivered_share": round(tot[3] / tot[2], 4) if tot[2] else None}

    out = []
    for c in changes:
        t = c["t"]
        out.append({**c, "before_30s": window(t - WINDOW_S, t), "after_30s": window(t, t + WINDOW_S)})
    return out


def loop_compare(evs, drive):
    shots = [(s["wall_start"] - 2, s["wall_end"] + 2) for s in (drive or {}).get("screenshots", [])]
    groups = defaultdict(list)
    for e in evs:
        if e["kind"] != "loop_rate":
            continue
        w1 = e.get("wall_end")
        w0 = w1 - e["wall_s"] if w1 else None
        if w1 and any(a < w1 and w0 < b for a, b in shots):
            continue
        n = e["panel_status_requests"]
        mode = "open" if n >= 0.8 * e["wall_s"] else ("closed" if n == 0 else "mixed")
        groups[(mode, e["gcs_phase"] in ("sweep", "recall", "start"))].append(e)

    def avg(rows, k):
        v = [r[k] for r in rows if r.get(k) is not None]
        return round(sum(v) / len(v), 4) if v else None

    out = {}
    for (mode, sweeping), rows in sorted(groups.items()):
        key = f"{mode}_{'sweep' if sweeping else 'other_phases'}"
        out[key] = {"windows": len(rows), "sim_s": round(sum(r["sim_s"] for r in rows), 1),
                    **{k: avg(rows, k) for k in ("rtf", "radio_ticks_per_sim_s", "radio_tick_ms_mean",
                                                 "gcs_loops_per_wall_s", "panel_status_requests",
                                                 "panel_status_build_ms")}}
    for ph in ("sweep", "other_phases"):
        o, c = out.get(f"open_{ph}"), out.get(f"closed_{ph}")
        if o and c:
            out[f"change_open_vs_closed_{ph}_pct"] = {
                k: round(100 * (o[k] - c[k]) / c[k], 2) for k in ("rtf", "radio_ticks_per_sim_s", "gcs_loops_per_wall_s")
                if o[k] and c[k]}
    return out


def gz_sizes(run_dir):
    path = os.path.join(run_dir, "packets.csv.gz")
    raw = 0
    rows = 0
    with gzip.open(path, "rb") as f:
        for line in f:
            raw += len(line)
            rows += 1
    return {"compressed_bytes": os.path.getsize(path), "uncompressed_bytes": raw, "rows_incl_header": rows,
            "ratio": round(raw / os.path.getsize(path), 1)}


def main(run_dir, kit_dir, drive_path=None):
    cfg = load_config()
    params = load_params(cfg["params_file"])
    evs = events(run_dir)
    drive = json.load(open(drive_path)) if drive_path else None
    applied = [e for e in evs if e["kind"] == "radio_param"]
    requested = [e for e in evs if e["kind"] == "panel_change"]
    changes = []
    for req in requested:
        app = next((a for a in applied if a["param"] == req["param"] and a["new"] == req["value"]
                    and a["t_common_s"] >= req["t_common_s"]), None)
        changes.append({"param": req["param"], "value": req["value"], "requested_t": req["t_common_s"],
                        "t": app["t_common_s"] if app else None, "old": app["old"] if app else None})
    t0 = next((e["t0"] for e in evs if e["kind"] == "command_sent" and e.get("cmd") == "START"), None)
    for c in changes:
        c["since_start_s"] = round(c["t"] - t0, 2) if (t0 and c["t"]) else None
    recall_req = [e for e in evs if e["kind"] == "recall_requested"]
    recall_sent = [e for e in evs if e["kind"] == "command_sent" and e.get("cmd") == "RECALL"]
    recall_rx = {e["node"]: e["t_common_s"] for e in evs if e["kind"] == "recall_received"}
    landed = json.load(open(os.path.join(run_dir, "summary.json")))["landed"]
    kit_name = os.path.basename(os.path.normpath(kit_dir)) if kit_dir else ""
    result = {
        "panel_changes": delivery_windows(run_dir, [c for c in changes if c["t"] is not None]),
        "panel_buttons": [{k: e.get(k) for k in ("t_common_s", "button", "accepted", "message")}
                          for e in evs if e["kind"] == "panel_button"],
        "recall": {"requested_from": [e.get("source") for e in recall_req],
                   "requested_t": recall_req[0]["t_common_s"] if recall_req else None,
                   "flooded_t": recall_sent[0]["t_common_s"] if recall_sent else None,
                   "received_t": recall_rx, "all_received": len(recall_rx) == len(landed)},
        "landed": landed,
        "loop_rate_open_vs_closed": loop_compare(evs, drive),
        "packets_log": gz_sizes(run_dir),
        "names": {"our_run_folder": os.path.basename(os.path.normpath(run_dir)), "kit_run_folder": kit_name,
                  "both_named_mpstme_skyquest": "mpstme_skyquest" in os.path.basename(os.path.normpath(run_dir))
                  and kit_name.startswith("mpstme_skyquest")},
    }
    if kit_dir:
        result["kit_log"] = kit_check(kit_dir, run_dir, cfg, params)
    with open(os.path.join(run_dir, "t5b_check.json"), "w") as f:
        json.dump(result, f, indent=1, default=str)
    print(json.dumps(result, indent=1, default=str))


if __name__ == "__main__":
    # kit folder "-" = none (dry runs)
    main(sys.argv[1], None if sys.argv[2] == "-" else sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None)
