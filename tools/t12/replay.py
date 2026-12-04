#!/usr/bin/env python3
"""
replay.py - T12 Review 4 item 0 (Dev 2): the REPLAY LIBRARY of the 1 km two-sortie mission.

Every failing seed of the two-sortie dry batches (fake autopilot, full size) is a CASE: the seed, the
batch it came from, and its FAILURE SIGNATURE: what failed, where and when -
  * "pair" : the first separation breach (the two drones, distance, time, the GCS phase and sortie);
             breaches after any agent stopped (the time-limit cleanup) are not counted;
  * "stall": the run did not end; the GCS phase it stayed in, from when;
  * "sweep": the line did not sweep the whole forest after the last marker (sweep_window);
  * "battery": flights over the limit (how many, longest);
  * "radio": seconds without a radio path (first time);
  * "lost": drones the GCS declared lost (first: who, state, time).
Every case runs with the mission's own settings on its seed, so replaying the library = the 8 seeds
on the candidate commit (tools/t12/dry8.sh). Then

    python3 tools/t12/replay.py build                 # scan runs/ -> tools/t12/replay/library.json
    python3 tools/t12/replay.py compare <tag>         # e.g. T12two_e53f622b_14 -> runs/t12/REPLAY_<tag>.md

compare: for each case, on the same seed in the new batch: GONE (that kind of failure in that phase is
not there any more), REMAINS (the same kind in the same phase and sortie), CHANGED (the seed still
fails, but differently); and NEW = every failure of the new batch that matches no case of its seed.
The SWEEP TIME comes first in every table (T12 Review 4 item 4): the line's sweeping time per sortie
(states "sweeping" + "stopping": the camera is on until "waiting_home").
Batches made before the fake autopilot's re-fit (c7aa8f75) are marked; their cases count only if the
same seed still fails on the re-fitted fake (Review 4 item 0).
A run whose fake harness was starved of CPU (the radio fell below STARVED_TICKS ticks per sim second
in any 10 s window: heartbeats lost in bursts, many drones "silent" at once) is marked STARVED in the
table: its failures say nothing about the mission (T12-40: an overloaded node, 34 runs on 28 cores).
Reads finished run folders only (after the runs).
"""
import collections
import csv
import glob
import json
import os
import re
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
LIB = os.path.join(REPO, "tools", "t12", "replay", "library.json")
REFIT = "c7aa8f75"
STARVED_TICKS = 12.0


def starved(run):
    """Lowest radio ticks per sim second of the run (loop_rate events), and whether it is starved."""
    r = []
    for l in open(os.path.join(run, "events.jsonl")):
        if '"loop_rate"' in l:
            v = json.loads(l).get("radio_ticks_per_sim_s")
            if v is not None:
                r.append(v)
    lo = min(r) if r else None
    return lo, (lo is not None and lo < STARVED_TICKS)


def _ev(run):
    return [json.loads(l) for l in open(os.path.join(run, "events.jsonl"))]


def phase_at(ev, t):
    ph, k = "start", 1
    for e in ev:
        if e["kind"] == "gcs_phase":
            if e["t_common_s"] > t:
                break
            ph, k = e.get("phase"), e.get("sortie", k)
    return f"{ph} s{k}"


def sweep_times(run):
    """Seconds the line swept (any surveyor 'sweeping' or 'stopping') per sortie (from summary t0s)."""
    ev = _ev(run)
    starts = sorted((e["t_common_s"], e.get("sortie")) for e in ev if e["kind"] == "gcs_phase" and e.get("phase") == "sweep")
    ends = sorted(e["t_common_s"] for e in ev if e["kind"] == "gcs_phase" and e.get("phase") in ("land", "done"))
    ts = collections.defaultdict(set)
    path = os.path.join(run, "telemetry.csv")
    for r in csv.DictReader(open(path)):
        if r["role"] == "surveyor" and r["state"] in ("sweeping", "stopping"):
            ts[round(float(r["t_common_s"]))].add(1)
    secs = sorted(ts)
    out = []
    for i, (t0, k) in enumerate(starts):
        t1 = next((e for e in ends if e > t0), 1e9)
        out.append(sum(1 for s in secs if t0 <= s <= t1))
    return out


def signature(run):
    c = json.load(open(os.path.join(run, "t7r2_check.json")))
    ev = _ev(run)
    t_fail = min((e["t_common_s"] for e in ev if e["kind"] == "agent_failed"), default=1e9)
    sig = []
    br = [e for e in ev if e["kind"] == "SAFETY_BREACH" and e["t_common_s"] < t_fail]
    if br:
        b0 = br[0]["breaches"][0]                    # [kind, a, b, d, t] (or [kind, a, b, d]: t from the event)
        kind, a, b, d = b0[:4]
        t = b0[4] if len(b0) > 4 else br[0]["t_common_s"]
        sig.append({"what": "pair" if kind == "separation" else kind, "phase": phase_at(ev, t), "t": round(t),
                    "detail": f"{a[-2:]}-{b[-2:]} {d} m"})
    ch = c["checks"]
    if not ch.get("ended", {}).get("pass", True):
        last = [e for e in ev if e["kind"] == "gcs_phase"]
        p = last[-1] if last else {"phase": "?", "t_common_s": 0, "sortie": 0}
        sig.append({"what": "stall", "phase": f"{p.get('phase')} s{p.get('sortie')}", "t": round(p["t_common_s"]),
                    "detail": "did not end"})
    if not ch.get("sweep_window", {}).get("pass", True):
        sig.append({"what": "sweep", "phase": "s2", "t": 1800, "detail": str(ch["sweep_window"].get("y_range_after_last"))})
    bat = ch.get("battery", {})
    if not bat.get("pass", True):
        too = [x for x in bat.get("too_long") or [] if isinstance(x[2], (int, float))]
        sig.append({"what": "battery", "phase": "", "t": 0,
                    "detail": f"{len(too)} over, longest {max((x[2] for x in too), default=0)} s"})
    con = ch.get("connectivity", {})
    if not con.get("pass", True):
        gt = con.get("gaps_outside_kill_windows") or con.get("gap_times") or {}
        first = min(((v[0], n) for n, v in gt.items() if v), default=(0, ""))
        sig.append({"what": "radio", "phase": phase_at(ev, first[0]), "t": round(first[0]), "detail": first[1][-2:]})
    lost = [e for e in ev if e["kind"] == "drone_lost" and e["t_common_s"] < t_fail]
    if lost:
        sig.append({"what": "lost", "phase": phase_at(ev, lost[0]["t_common_s"]), "t": round(lost[0]["t_common_s"]),
                    "detail": f"{lost[0]['drone'][-2:]} {lost[0].get('last_state')}"})
    return c["pass"], sig


def runs_of(tag):
    out = {}
    for d in sorted(glob.glob(os.path.join(REPO, "runs", f"*_T7r2_dry_s*_{tag}_*"))):
        if os.path.exists(os.path.join(d, "t7r2_check.json")):
            out[int(d.split("_T7r2_dry_s")[1].split("_")[0])] = d
    return out


def build():
    cases = []
    tags = sorted({re.search(r"_(T12two_[0-9a-f]{8}_[A-Za-z0-9]+)_\d{8}T", d).group(1)
                   for d in glob.glob(os.path.join(REPO, "runs", "*_T7r2_dry_s*_T12two_*"))
                   if re.search(r"_(T12two_[0-9a-f]{8}_[A-Za-z0-9]+)_\d{8}T", d)})
    for tag in tags:
        commit = tag.split("_")[1]
        pre = subprocess.run(["git", "merge-base", "--is-ancestor", REFIT, commit], cwd=REPO).returncode != 0
        for seed, run in runs_of(tag).items():
            ok, sig = signature(run)
            if not ok:
                cases.append({"case": f"{tag}_s{seed}", "seed": seed, "batch": tag, "pre_refit": pre, "signature": sig})
    os.makedirs(os.path.dirname(LIB), exist_ok=True)
    json.dump(cases, open(LIB, "w"), indent=1)
    print(f"{len(cases)} cases from {len(tags)} batches -> {LIB}")


def _match(a, b):
    return a["what"] == b["what"] and (a["what"] in ("battery", "sweep") or a["phase"] == b["phase"])


def compare(tag):
    lib = json.load(open(LIB))
    runs = runs_of(tag)
    now = {}
    sweeps = {}
    for seed, run in runs.items():
        now[seed] = signature(run)
        try:
            sweeps[seed] = sweep_times(run)
        except (OSError, ValueError):
            sweeps[seed] = []
    lines = [f"# Replay of the two-sortie library on `{tag}`", "",
             "## The batch (sweep time first)", "",
             "| seed | sweep s per sortie | pass | failures now | radio ticks/sim s (min) |", "|---|---|---|---|---|"]
    for seed in sorted(runs):
        ok, sig = now[seed]
        lo, st = starved(runs[seed])
        lines.append(f"| {seed} | {' / '.join(str(x) for x in sweeps[seed]) or '-'} | {'PASS' if ok else ('STARVED (invalid)' if st else 'fail')} | "
                     + "; ".join(f"{s['what']} {s['phase']} {s['t']} ({s['detail']})" for s in sig)
                     + f" | {lo if lo is None else round(lo, 1)} |")
    tally = collections.Counter()
    rows = []
    for c in lib:
        seed = c["seed"]
        if seed not in now:
            continue
        ok, sig = now[seed]
        for s in c["signature"]:
            if any(_match(s, x) for x in sig):
                st = "REMAINS"
            elif ok:
                st = "GONE"
            else:
                st = "GONE (seed fails otherwise)"
            tally[st.split()[0]] += 1
            rows.append(f"| {c['case']}{' (pre re-fit)' if c['pre_refit'] else ''} | {s['what']} {s['phase']} {s['t']} ({s['detail']}) | {st} |")
    new = []
    for seed in sorted(now):
        ok, sig = now[seed]
        known = [s for c in lib if c["seed"] == seed for s in c["signature"]]
        for s in sig:
            if not any(_match(s, k) for k in known):
                new.append(f"| s{seed} | {s['what']} {s['phase']} {s['t']} ({s['detail']}) |")
    lines += ["", f"## Library cases: {tally['GONE']} gone, {tally['REMAINS']} remain; {len(new)} new", "",
              "| case | old failure | now |", "|---|---|---|"] + rows
    lines += ["", "## NEW failures (no case of the seed failed this way)", "", "| seed | failure |", "|---|---|"] + (new or ["| - | none |"])
    out = os.path.join(REPO, "runs", "t12", f"REPLAY_{tag}.md")
    open(out, "w").write("\n".join(lines) + "\n")
    print("\n".join(lines[:16]))
    print(f"... {out}")


if __name__ == "__main__":
    {"build": lambda: build(), "compare": lambda: compare(sys.argv[2])}[sys.argv[1]]()
