#!/usr/bin/env python3
"""
breach_tag.py - T9 Review 3 item 8 (D57 c): tag every separation breach of a run as
COMMAND or PHYSICS. After a run only (it reads our own telemetry.csv, never ground truth).

A breach = an episode in which two AIRBORNE drones were closer than R_SAFE (test/params.yaml).
For each episode, at its closest approach and over the `window` seconds before it, we compare
the two drones' COMMANDED positions (the setpoints we sent: telemetry columns cmd_x, cmd_y,
cmd_z) with their ACTUAL positions:

    COMMAND   our setpoints themselves came within R_SAFE + the run-time buffer
              (safety.runtime_buffer_m) at some moment in that window: our plan or our
              steering put the drones there. Every COMMAND breach is a bug to fix.
    PHYSICS   our setpoints stayed at least R_SAFE + buffer apart over the whole window; only
              the drones' actual flight (overshoot, braking, lag) went inside.

Episodes come from the telemetry (interpolated to 0.1 s) AND from the harness monitor's own
breach records (events SAFETY_BREACH / SAFETY_BREACH_END, 10 Hz): telemetry at 5 Hz can miss a
short dip below R_SAFE that the monitor saw; such a breach is tagged at the monitor's moment.

A drone with no setpoint at a moment (on the autopilot's own LAND, for example) counts with
its actual position there (flagged `no_setpoint_s`).

    python3 -m analysis.breach_tag runs/<run folder> [...]           # print + write breach_tags.json
    python3 -m analysis.breach_tag --batch runs/t9_batches/<name>     # every run of a batch + a table

The per-run result also goes into t9_check.json ("breach_tags") through analysis/t9_check.py.
"""

import argparse
import csv
import glob
import gzip
import json
import math
import os

import numpy as np

from mission.settings import load_config

GRID_S = 0.1            # the episode search grid (s); telemetry is interpolated onto it
MERGE_S = 1.0           # two inside-spans of one pair closer than this in time are one episode


def _load(run_dir):
    path = os.path.join(run_dir, "telemetry.csv")
    f = gzip.open(path + ".gz", "rt") if not os.path.exists(path) and os.path.exists(path + ".gz") else open(path)
    per = {}
    with f:
        for r in csv.DictReader(f):
            d = per.setdefault(r["drone"], {"t": [], "p": [], "c": [], "s": []})
            d["t"].append(float(r["t_common_s"]))
            d["p"].append((float(r["x"]), float(r["y"]), float(r["z"])))
            try:
                d["c"].append((float(r["cmd_x"]), float(r["cmd_y"]), float(r["cmd_z"])))
            except (TypeError, ValueError, KeyError):
                d["c"].append((math.nan, math.nan, math.nan))
            d["s"].append(r.get("state", ""))
    for d in per.values():
        o = np.argsort(d["t"], kind="stable")
        d["t"] = np.asarray(d["t"])[o]
        d["p"] = np.asarray(d["p"])[o]
        d["c"] = np.asarray(d["c"])[o]
        d["s"] = [d["s"][i] for i in o]
    return per


def _on_grid(d, grid):
    """Actual position: linear interpolation; setpoint: the last one sent (sample and hold),
    the actual position where there is none. NaN outside the drone's logged time."""
    t = d["t"]
    pos = np.stack([np.interp(grid, t, d["p"][:, k]) for k in range(3)], axis=1)
    i = np.clip(np.searchsorted(t, grid, side="right") - 1, 0, len(t) - 1)
    cmd = d["c"][i].copy()
    none = np.isnan(cmd[:, 0])
    cmd[none] = pos[none]
    out = (grid < t[0]) | (grid > t[-1])
    pos[out] = np.nan
    cmd[out] = np.nan
    return pos, cmd, none, i


def tag_run(run_dir, r_safe=None, buffer_m=None, window_s=None, air_m=None):
    cfg = load_config()
    summ = {}
    try:
        summ = json.load(open(os.path.join(run_dir, "summary.json")))
    except (OSError, ValueError):
        pass
    params = summ.get("params") or {}
    r_safe = float(r_safe if r_safe is not None else params.get("R_SAFE", 20.0))
    sf = cfg.get("safety") or {}
    buffer_m = float(buffer_m if buffer_m is not None else sf.get("runtime_buffer_m", 1.0))
    window_s = float(window_s if window_s is not None else sf.get("tag_window_s", 10.0))
    air_m = float(air_m if air_m is not None else cfg["fleet"]["airborne_above_m"])
    lim_cmd = r_safe + buffer_m
    per = _load(run_dir)
    names = sorted(per)
    t0 = min(per[n]["t"][0] for n in names)
    t1 = max(per[n]["t"][-1] for n in names)
    grid = np.arange(t0, t1 + GRID_S / 2, GRID_S)
    G = {n: _on_grid(per[n], grid) for n in names}
    w = int(round(window_s / GRID_S))
    eps = []
    for ia, a in enumerate(names):
        pa, ca, na, ia_i = G[a]
        for b in names[ia + 1:]:
            pb, cb, nb, ib_i = G[b]
            with np.errstate(invalid="ignore"):
                d = np.linalg.norm(pa - pb, axis=1)
                inside = (pa[:, 2] > air_m) & (pb[:, 2] > air_m) & (d < r_safe)
            if not inside.any():
                continue
            idx = np.flatnonzero(inside)
            spans, s0, prev = [], idx[0], idx[0]
            for k in idx[1:]:
                if (k - prev) * GRID_S > MERGE_S:
                    spans.append((s0, prev))
                    s0 = k
                prev = k
            spans.append((s0, prev))
            for s0, s1 in spans:
                k = s0 + int(np.nanargmin(d[s0:s1 + 1]))
                lo = max(0, k - w)
                dc = np.linalg.norm(ca[lo:k + 1] - cb[lo:k + 1], axis=1)
                j = lo + int(np.nanargmin(dc))
                cmin = float(dc[j - lo])
                ev = {"a": a, "b": b, "tag": "COMMAND" if cmin < lim_cmd else "PHYSICS",
                      "start": round(float(grid[s0]), 1), "end": round(float(grid[s1]), 1),
                      "closest_m": round(float(d[k]), 2), "at": round(float(grid[k]), 1),
                      "cmd_at_closest_m": round(float(np.linalg.norm(ca[k] - cb[k])), 2),
                      "cmd_min_in_window_m": round(cmin, 2), "cmd_min_at": round(float(grid[j]), 1),
                      "where_xy": [round(float((pa[k, 0] + pb[k, 0]) / 2), 1), round(float((pa[k, 1] + pb[k, 1]) / 2), 1)],
                      "z": [round(float(pa[k, 2]), 1), round(float(pb[k, 2]), 1)],
                      "states": [per[a]["s"][ia_i[k]], per[b]["s"][ib_i[k]]],
                      "actual_xyz": [[round(float(v), 2) for v in pa[k]], [round(float(v), 2) for v in pb[k]]],
                      "cmd_xyz": [[round(float(v), 2) for v in ca[k]], [round(float(v), 2) for v in cb[k]]],
                      "no_setpoint_s": [round(float(na[lo:k + 1].sum()) * GRID_S, 1),
                                        round(float(nb[lo:k + 1].sum()) * GRID_S, 1)]}
                eps.append(ev)
    # breaches the monitor saw that the telemetry grid missed (or saw shallower)
    mon = {}
    try:
        for line in open(os.path.join(run_dir, "events.jsonl")):
            e = json.loads(line)
            if e["kind"] == "SAFETY_BREACH":
                for br in e.get("breaches") or []:
                    if br[0] == "separation":
                        mon.setdefault(tuple(sorted(br[1:3])), []).append((float(br[4]), float(br[3])))
            elif e["kind"] == "SAFETY_BREACH_END" and "min_m" in e:
                # geofence episodes ("b": "geofence") carry max_out_m, not min_m: not a pair breach
                mon.setdefault(tuple(sorted((e["a"], e["b"]))), []).append((float(e["at"]), float(e["min_m"])))
    except OSError:
        pass
    for (a, b), hits in mon.items():
        for tm, dm in hits:
            if dm >= r_safe:              # parked-pair limits are not separation breaches here
                continue
            old = next((e for e in eps if {e["a"], e["b"]} == {a, b} and e["start"] - MERGE_S <= tm <= e["end"] + MERGE_S), None)
            if old is not None:
                if dm < old["closest_m"]:
                    old.update(closest_m=round(dm, 2), monitor=True)
                continue
            if a not in G or b not in G:
                continue
            k = int(np.clip(round((tm - t0) / GRID_S), 0, len(grid) - 1))
            lo = max(0, k - w)
            pa, ca, na, ia_i = G[a]
            pb, cb, nb, ib_i = G[b]
            dc = np.linalg.norm(ca[lo:k + 1] - cb[lo:k + 1], axis=1)
            j = lo + int(np.nanargmin(dc))
            cmin = float(dc[j - lo])
            eps.append({"a": a, "b": b, "tag": "COMMAND" if cmin < lim_cmd else "PHYSICS",
                        "start": round(tm, 1), "end": round(tm, 1), "closest_m": round(dm, 2), "at": round(tm, 1),
                        "monitor": True,
                        "cmd_at_closest_m": round(float(np.linalg.norm(ca[k] - cb[k])), 2),
                        "cmd_min_in_window_m": round(cmin, 2), "cmd_min_at": round(float(grid[j]), 1),
                        "where_xy": [round(float((pa[k, 0] + pb[k, 0]) / 2), 1), round(float((pa[k, 1] + pb[k, 1]) / 2), 1)],
                        "z": [round(float(pa[k, 2]), 1), round(float(pb[k, 2]), 1)],
                        "states": [per[a]["s"][ia_i[k]], per[b]["s"][ib_i[k]]],
                        "actual_xyz": [[round(float(v), 2) for v in pa[k]], [round(float(v), 2) for v in pb[k]]],
                        "cmd_xyz": [[round(float(v), 2) for v in ca[k]], [round(float(v), 2) for v in cb[k]]],
                        "no_setpoint_s": [round(float(na[lo:k + 1].sum()) * GRID_S, 1),
                                          round(float(nb[lo:k + 1].sum()) * GRID_S, 1)]})
    eps.sort(key=lambda e: e["at"])
    by = {tg: [e for e in eps if e["tag"] == tg] for tg in ("COMMAND", "PHYSICS")}
    return {"r_safe_m": r_safe, "buffer_m": buffer_m, "cmd_limit_m": lim_cmd, "window_s": window_s,
            "count": len(eps), "command": len(by["COMMAND"]), "physics": len(by["PHYSICS"]),
            "closest_command_m": min((e["closest_m"] for e in by["COMMAND"]), default=None),
            "closest_physics_m": min((e["closest_m"] for e in by["PHYSICS"]), default=None),
            "episodes": eps}


def batch_table(batch_dir):
    """Markdown: one row per run + the batch total (count by tag, closest per tag, where)."""
    rows, tot = [], {"COMMAND": [], "PHYSICS": []}
    for d in sorted(glob.glob(os.path.join(batch_dir, "*", "run_dir.txt"))):
        label = os.path.basename(os.path.dirname(d))
        run = open(d).read().strip()
        try:
            res = tag_run(run)
        except (OSError, ValueError, KeyError) as exc:
            rows.append(f"| {label} | error: {exc} | | | | |")
            continue
        with open(os.path.join(run, "breach_tags.json"), "w") as f:
            json.dump(res, f, indent=1)
        for e in res["episodes"]:
            tot[e["tag"]].append((label, e))
        where = "; ".join(f"{e['tag'][0]} {e['a'][-2:].strip('_')}-{e['b'][-2:].strip('_')} "
                          f"{e['closest_m']} m @{e['at']:.0f} s ({e['states'][0]}/{e['states'][1]})"
                          for e in res["episodes"][:4])
        rows.append(f"| {label} | {res['command']} | {res['physics']} | {res['closest_command_m']} | "
                    f"{res['closest_physics_m']} | {where or '-'} |")
    head = ("| run | COMMAND | PHYSICS | closest COMMAND (m) | closest PHYSICS (m) | first breaches "
            "(tag pair closest time states) |\n|---|---|---|---|---|---|\n")
    total = (f"| **total** | {len(tot['COMMAND'])} | {len(tot['PHYSICS'])} | "
             f"{min((e['closest_m'] for _, e in tot['COMMAND']), default='-')} | "
             f"{min((e['closest_m'] for _, e in tot['PHYSICS']), default='-')} | |\n")
    return head + "\n".join(rows) + "\n" + total


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="*")
    ap.add_argument("--batch", default=None)
    a = ap.parse_args()
    if a.batch:
        t = batch_table(a.batch)
        with open(os.path.join(a.batch, "BREACHES.md"), "w") as f:
            f.write(f"# Breach tags (D57 c): {os.path.basename(a.batch.rstrip('/'))}\n\n{t}")
        print(t)
    for r in a.runs:
        res = tag_run(r)
        with open(os.path.join(r, "breach_tags.json"), "w") as f:
            json.dump(res, f, indent=1)
        print(f"{os.path.basename(r)}: {res['count']} breaches, COMMAND {res['command']} "
              f"(closest {res['closest_command_m']}), PHYSICS {res['physics']} (closest {res['closest_physics_m']})")
        for e in res["episodes"]:
            print(f"  {e['tag']:8s} {e['a']} - {e['b']} {e['closest_m']} m @ {e['at']} s; setpoints "
                  f"{e['cmd_at_closest_m']} m then, min {e['cmd_min_in_window_m']} m @ {e['cmd_min_at']}; {e['states']}")


if __name__ == "__main__":
    main()
