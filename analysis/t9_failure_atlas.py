#!/usr/bin/env python3
"""
t9_failure_atlas.py - T9: where and how EVERY T9 run so far failed (after the runs only).

For every finished T9 run (dry batches runs/t9_batches/*/<label>/ and the simulator shakedowns
runs/mpstme_skyquest_T9_sim_*): every separation breach episode (analysis/breach_tag.py: the two
drones, their states, where, COMMAND / PHYSICS), the corridor exits, the safety holds (who held for
whom, how long, in which states), how far the run got (handovers, sim time, why it ended).
Then one table set over all of them:
  * breaches by ZONE (pads / corridor / relay-3 corner by lane 0 / the line / the line's turn ends)
    and by the two drones' STATES, first breach of a run vs later ones (later = cascade),
  * the time of the first breach and how many handovers were done before it,
  * the holds that lasted longest (a long hold is where a run leaves its plan),
  * corridor exits by place.
Writes runs/t9loop/atlas/ATLAS.md and atlas.json.

    python3 -m analysis.t9_failure_atlas [--procs 8] [--batches b004 b005 ...]

Reads finished run folders only (never during a run). No ground truth: our own telemetry, events.
"""
import argparse
import collections
import glob
import json
import os
import re
from concurrent.futures import ProcessPoolExecutor

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(REPO, "runs", "t9loop", "atlas")
LANE0_X = -221.35


def zone(x, y):
    """A name for where (x, y) is: the places T9 fails at (T9.md decision log)."""
    if x != x or y != y:                          # (NaN: a monitor-only breach, between telemetry rows)
        return "unknown place (monitor only)"
    if x < -345:
        return "pads"
    if x < -262:
        return "corridor (V, before the forest edge)"
    if x < -200:
        return "west edge: relay 3 / lane 0 corner" + (" (turn end)" if abs(y) > 190 else "")
    return "line" + (" (turn end)" if abs(y) > 190 else "")


def pair_states(ep):
    s = [str(x or "?") for x in (ep.get("states") or ["?", "?"])]
    return " + ".join(sorted(s))


def one_run(item):
    src, label, run_dir = item
    out = {"src": src, "label": label, "run_dir": os.path.relpath(run_dir, REPO), "ok": True}
    try:
        summ = json.load(open(os.path.join(run_dir, "summary.json")))
    except (OSError, ValueError):
        summ = {}
    out["sim_s"] = summ.get("sim_s")
    out["end_reason"] = str(summ.get("end_reason") or summ.get("end") or "")[:80]
    # breaches: the cached tags if there are any, else tag now (and cache them)
    bt_path = os.path.join(run_dir, "breach_tags.json")
    tags = None
    if os.path.exists(bt_path):
        try:
            tags = json.load(open(bt_path))
        except ValueError:
            tags = None
    if tags is None or "episodes" not in tags:
        try:
            from analysis.breach_tag import tag_run
            tags = tag_run(run_dir)
            json.dump(tags, open(bt_path, "w"), indent=1, default=str)
        except Exception as exc:                       # (a run that cannot be tagged is reported, not dropped)
            out["ok"] = False
            out["why"] = f"breach_tag: {exc}"[:200]
            tags = {"episodes": []}
    eps = sorted(tags.get("episodes") or [], key=lambda e: e.get("start", e.get("at", 0)))
    # a monitor-only breach (between two 5 Hz telemetry rows) has no place: the midpoint of the two
    # drones' nearest telemetry rows, and their states there
    if any((e.get("where_xy") or [float("nan")])[0] != (e.get("where_xy") or [float("nan")])[0] for e in eps):
        import bisect
        import csv
        tel = {}
        with open(os.path.join(run_dir, "telemetry.csv")) as f:
            for row in csv.DictReader(f):
                tel.setdefault(row["drone"], []).append((float(row["t_common_s"]), float(row["x"]), float(row["y"]),
                                                         float(row["z"]), row["state"]))

        def near(n, t):
            rows = tel.get(n) or []
            k = bisect.bisect_left(rows, (t,))
            cand = [rows[i] for i in (k - 1, k) if 0 <= i < len(rows)]
            return min(cand, key=lambda r: abs(r[0] - t)) if cand else None
        for e in eps:
            w = e.get("where_xy") or [float("nan")]
            if w[0] == w[0]:
                continue
            t = float(e.get("at") or e.get("start"))
            ra, rb = near(e["a"], t), near(e["b"], t)
            if ra and rb:
                e["where_xy"] = [round((ra[1] + rb[1]) / 2, 1), round((ra[2] + rb[2]) / 2, 1)]
                e["z"] = [ra[3], rb[3]]
                if not e.get("states") or "?" in [str(x or "?") for x in e["states"]]:
                    e["states"] = [ra[4], rb[4]]
    out["episodes"] = [{k: e.get(k) for k in ("a", "b", "tag", "start", "end", "closest_m", "at", "where_xy",
                                               "states", "z")} for e in eps]
    # events: handovers, holds, geofence breaches, the GCS's job repairs
    holds, open_h, fence, hand, lost = [], {}, [], [], []
    ev = os.path.join(run_dir, "events.jsonl")
    if os.path.exists(ev):
        for line in open(ev):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            k, t = e.get("kind"), e.get("t_common_s")
            if k == "handover" and e.get("node") == "GCS":
                hand.append(t)
            elif k == "safety_hold":
                open_h[e.get("node")] = (t, e.get("other"), e.get("state"), e.get("distance_m"), e.get("limit_m"),
                                         e.get("speed_mps"))
            elif k == "safety_hold_end" and e.get("node") in open_h:
                t0, oth, st, d, lim, v = open_h.pop(e.get("node"))
                holds.append({"node": e.get("node"), "other": oth, "t": t0, "held_s": e.get("held_s"), "state": st,
                              "d": d, "limit": lim, "v": v})
            elif k == "SAFETY_BREACH":
                for b in e.get("breaches") or []:
                    if b[0] == "geofence":
                        m = re.search(r"\((-?[\d.]+), (-?[\d.]+)\) is ([\d.]+) m outside", str(b[2]))
                        if m:
                            fence.append({"who": b[1], "t": t, "x": float(m.group(1)), "y": float(m.group(2)),
                                          "out_m": float(m.group(3))})
            elif k in ("drone_lost", "lost"):
                lost.append({"t": t, "who": e.get("node") or e.get("who")})
    # one fence entry per drone per 10 s (the monitor reports every tick)
    fz, last = [], {}
    for f in fence:
        if f["who"] in last and f["t"] - last[f["who"]] < 10.0:
            continue
        last[f["who"]] = f["t"]
        fz.append(f)
    out.update(handovers=len(hand), holds=holds, fence=fz, lost=lost)
    out["first_breach"] = out["episodes"][0] if out["episodes"] else None
    out["handovers_before_first"] = (sum(1 for h in hand if h < out["first_breach"]["start"])
                                     if out["first_breach"] else len(hand))
    return out


def collect(batches):
    items = []
    for b in batches:
        for d in sorted(glob.glob(os.path.join(REPO, "runs", "t9_batches", b, "*", "run_dir.txt"))):
            lab = os.path.basename(os.path.dirname(d))
            rd = open(d).read().strip()
            chk = os.path.join(os.path.dirname(d), "t9_check.json")
            if not os.path.exists(os.path.join(rd, "telemetry.csv")) or not os.path.exists(chk):
                continue
            c = json.load(open(chk))
            br = c.get("batch_result") or {}
            if not (br.get("health") or {}).get("valid", True):
                continue                               # (INVALID runs, T9-82: not evidence)
            cmd = open(os.path.join(os.path.dirname(d), "stdout.log")).readline()
            kind = "case" if ("--kill" in cmd or "--radio" in cmd) else "plain"
            items.append((f"{b}/{kind}", lab, rd))
    for rd in sorted(glob.glob(os.path.join(REPO, "runs", "mpstme_skyquest_T9_sim_*"))):
        if os.path.exists(os.path.join(rd, "telemetry.csv")) and os.path.exists(os.path.join(rd, "summary.json")):
            items.append(("sim", os.path.basename(rd).replace("mpstme_skyquest_T9_sim_", ""), rd))
    return items


def tables(runs):
    md = ["# T9 failure atlas", "",
          f"Every valid T9 run with telemetry: {len(runs)} "
          f"({sum(r['src'].endswith('/plain') for r in runs)} plain dry, {sum(r['src'].endswith('/case') for r in runs)} "
          f"dry failure cases, {sum(r['src'] == 'sim' for r in runs)} simulator). Breach episodes from "
          "analysis/breach_tag.py (COMMAND = our own setpoints were inside R_SAFE + buffer in the 10 s before the "
          "closest moment; PHYSICS = the drones drifted inside). Zones: pads x < -345; corridor -345..-262; west "
          "edge (relay 3 beside lane 0, x -262..-200); line x > -200; turn end |y| > 190.", ""]
    eps = [(r, e, i == 0) for r in runs for i, e in enumerate(r["episodes"])]
    md += [f"**Runs with at least one breach: {sum(1 for r in runs if r['episodes'])} of {len(runs)}; "
           f"breach episodes: {len(eps)} ({sum(1 for _, e, _ in eps if e['tag'] == 'COMMAND')} COMMAND, "
           f"{sum(1 for _, e, _ in eps if e['tag'] == 'PHYSICS')} PHYSICS).**", ""]

    def zone_of(e):
        w = e.get("where_xy") or [0, 0]
        return zone(float(w[0]), float(w[1]))
    for title, sel in (("First breach of each run (the root, before any cascade)", lambda f: f),
                       ("Later breaches (mostly cascade)", lambda f: not f)):
        c = collections.Counter((zone_of(e), e["tag"]) for _, e, f in eps if sel(f))
        md += [f"## {title}", "", "| zone | COMMAND | PHYSICS | total |", "|---|---|---|---|"]
        zs = sorted({z for z, _ in c}, key=lambda z: -(c[(z, 'COMMAND')] + c[(z, 'PHYSICS')]))
        for z in zs:
            md.append(f"| {z} | {c[(z, 'COMMAND')]} | {c[(z, 'PHYSICS')]} | {c[(z, 'COMMAND')] + c[(z, 'PHYSICS')]} |")
        md.append("")
    c = collections.Counter((zone_of(e), pair_states(e), e["tag"]) for _, e, f in eps if f)
    md += ["## First breaches by zone and what the two drones were doing", "",
           "| zone | states | tag | runs | closest (m) |", "|---|---|---|---|---|"]
    for (z, s, t), n in c.most_common(25):
        cl = min(e["closest_m"] for _, e, f in eps if f and zone_of(e) == z and pair_states(e) == s and e["tag"] == t)
        md.append(f"| {z} | {s} | {t} | {n} | {cl:.2f} |")
    md.append("")
    fb = sorted(r["first_breach"]["start"] for r in runs if r["first_breach"])
    if fb:
        q = lambda p: fb[min(len(fb) - 1, int(p * len(fb)))]
        md += ["## When the first breach comes", "",
               f"Sim time of the first breach: earliest {fb[0]:.0f} s, quarter {q(0.25):.0f} s, median {q(0.5):.0f} s, "
               f"three quarters {q(0.75):.0f} s, latest {fb[-1]:.0f} s. Handovers done before it: median "
               f"{sorted(r['handovers_before_first'] for r in runs if r['first_breach'])[len(fb) // 2]} "
               f"(of ~32 planned).", ""]
    # long holds
    hl = [(r, h) for r in runs for h in r["holds"] if (h.get("held_s") or 0) >= 5.0]
    c = collections.Counter((h.get("state") or "?") for _, h in hl)
    md += ["## Long safety holds (>= 5 s: where runs leave their plan)", "",
           f"{len(hl)} holds of 5 s or more in {len({id(r) for r, _ in hl})} runs. By the holding drone's state:", "",
           "| state of the drone that held | holds >= 5 s | total held (s) |", "|---|---|---|"]
    for s, n in c.most_common(12):
        md.append(f"| {s} | {n} | {sum(h['held_s'] for _, h in hl if (h.get('state') or '?') == s):.0f} |")
    md.append("")
    # fence
    fz = [(r, f) for r in runs for f in r["fence"]]
    c = collections.Counter(zone(f["x"], f["y"]) for _, f in fz)
    md += ["## Corridor (geofence) exits", "", f"{len(fz)} exits in {len({id(r) for r, _ in fz})} runs "
           f"(largest {max([f['out_m'] for _, f in fz] or [0]):.1f} m outside).", "",
           "| zone | exits |", "|---|---|"] + [f"| {z} | {n} |" for z, n in c.most_common()] + [""]
    # per source
    md += ["## Per batch", "", "| batch | runs | with breach | median first breach (s) | median handovers before it |"
           " COMMAND / PHYSICS | fence exits |", "|---|---|---|---|---|---|---|"]
    by = collections.defaultdict(list)
    for r in runs:
        by[r["src"]].append(r)
    for s in sorted(by):
        rs = by[s]
        f = sorted(r["first_breach"]["start"] for r in rs if r["first_breach"])
        hb = sorted(r["handovers_before_first"] for r in rs)
        cm = sum(1 for r in rs for e in r["episodes"] if e["tag"] == "COMMAND")
        ph = sum(1 for r in rs for e in r["episodes"] if e["tag"] == "PHYSICS")
        md.append(f"| {s} | {len(rs)} | {len(f)} | {f[len(f) // 2]:.0f} | {hb[len(hb) // 2]} | {cm} / {ph} | "
                  f"{sum(len(r['fence']) for r in rs)} |" if f else
                  f"| {s} | {len(rs)} | 0 | - | {hb[len(hb) // 2]} | 0 / 0 | {sum(len(r['fence']) for r in rs)} |")
    bad = [r for r in runs if not r["ok"]]
    if bad:
        md += ["", "Runs that could not be tagged: " + "; ".join(f"{r['src']} {r['label']}: {r['why']}" for r in bad)]
    return md


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--procs", type=int, default=8)
    ap.add_argument("--batches", nargs="+", default=None)
    a = ap.parse_args()
    batches = a.batches or sorted(os.path.basename(p) for p in glob.glob(os.path.join(REPO, "runs", "t9_batches", "b0*"))
                                  if os.path.isdir(p))
    items = collect(batches)
    with ProcessPoolExecutor(a.procs) as ex:
        runs = list(ex.map(one_run, items))
    os.makedirs(OUT, exist_ok=True)
    json.dump(runs, open(os.path.join(OUT, "atlas.json"), "w"), indent=1, default=str)
    md = tables(runs)
    open(os.path.join(OUT, "ATLAS.md"), "w").write("\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()
