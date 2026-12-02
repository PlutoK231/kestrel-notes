"""T9 jam signatures across dry batches (after a run only; reads our own logs, never Gazebo).

Owner, 1 Dec: "make sure you are testing in such a manner that you don't unfix previous fixes".
Every jam fixed so far left a recognisable picture in the telemetry: a drone in the air that does
not move for minutes, in a given state, next to another drone in a given state. This tool finds
every such "stuck" drone in every run of the given batches, names the kind of jam by those
pictures (one per earlier fix), and prints one table, batch by batch, so a batch that brings an
old jam back shows it at once. A second table counts the runs that failed each run check, and a
third when the radio chain broke - a fix can also break something that is not a jam (T9-178).

    python analysis/t9_jams.py b024 b025 b026 b028 b029

A stuck drone: airborne (z > 2 m), within 3 m of one point from some moment until the run's last
sample (150 s before the lab's end, when every drone is told to land), for at least --stuck-s (300 s): a jam that never cleared (relays on station and drones
waiting their turn move again; they are not counted). Its kind is judged at the moment it got
stuck, from its own state and the nearest other drone. The EARLIEST stuck drone of a run is the
likely cause of the rest ("first" column); the others usually queue behind it.
"""
import argparse
import csv
import glob
import json
import math
import os
from collections import Counter, defaultdict

# kind -> (the fix that was meant to end it, plain-English picture)
KINDS = {
    "climb_top": ("T9-181", "a spare stopped just short of the top of its climb, under/beside a still drone"),
    "climb_under": ("T9-177/179", "a spare stopped low in its climb under a drone hovering over a nearby pad"),
    "lander_vs_departing": ("T9-182/185", "a lander held in its descent by a spare leaving near its pad"),
    "pad_taken": ("T9-180/186", "a lander over a pad another drone is parked on"),
    "late_spare_end": ("T9-183", "after the end, a drone low near the pads waiting while landers wait for it"),
    "landers_waiting": ("-", "landers hovering at the approach height waiting (the cause is another stuck drone)"),
    "finish_stuck": ("T9-187/189", "after the end, a spare finishing a swap (on its way, or in place) never handed over"),
    "queue_home": ("new", "drones queued on the way home / at the gates behind a jam"),
    "other": ("new", "not one of the known pictures"),
}


def load_run(d):
    ev = [json.loads(x) for x in open(os.path.join(d, "events.jsonl"))]
    tel = defaultdict(list)
    with open(os.path.join(d, "telemetry.csv")) as f:
        for r in csv.DictReader(f):
            tel[r["drone"]].append((float(r["t_common_s"]), float(r["x"]), float(r["y"]), float(r["z"]), r["state"]))
    return ev, tel


def at(track, t):
    """The last sample of a track at or before t (None before its first)."""
    lo, hi = 0, len(track) - 1
    if not track or track[0][0] > t:
        return None
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if track[mid][0] <= t:
            lo = mid
        else:
            hi = mid - 1
    return track[lo]


def stuck_drones(tel, stuck_s):
    """(name, anchor) for every drone airborne and within 3 m of one point from anchor[0] until its
    last sample, for at least stuck_s; earliest first."""
    out = []
    t_cut = max(tr[-1][0] for tr in tel.values() if tr) - 150.0   # (at the lab's end everyone is told to land)
    for n, tr in tel.items():
        anchor = None
        tr = [r for r in tr if r[0] <= t_cut]
        for t, x, y, z, st in tr:
            if z <= 2.0:
                anchor = None
                continue
            if anchor is None or math.dist(anchor[1:4], (x, y, z)) > 3.0:
                anchor = (t, x, y, z, st)
        if anchor is not None and tr and tr[-1][0] - anchor[0] >= stuck_s:
            out.append((n, anchor))
    return sorted(out, key=lambda o: o[1][0])


def classify(n, a, tel, mission_end, out_alt=45.0):
    t0, x, y, z, st = a
    others = []
    for m, tr in tel.items():
        if m == n:
            continue
        s = at(tr, t0 + 5.0)
        if s is not None:
            others.append((math.dist((x, y, z), s[1:4]), m, s))
    others.sort()
    near = others[0] if others else None
    ns = near[2][4] if near else None
    after_end = mission_end is not None and t0 >= mission_end - 1.0
    if after_end and st in ("taking_off", "job_out") and z < 55.0:
        return "late_spare_end", near            # (launched just before the RECALL)
    if after_end and st in ("riding_out", "waiting_45", "descending_in"):
        return "finish_stuck", near              # (still on its way out to finish)
    if after_end and st in ("on_station", "stopping"):
        return "queue_home", near                # (the formation waiting its turn behind a jam)
    if st == "taking_off":
        if z >= out_alt - 3.0:
            return "climb_top", near
        return "climb_under", near
    if st in ("landing", "pad_approach", "to_pad", "at_gate"):
        # a drone parked on the pad under us?
        for _d, m, s in others:
            if s[3] < 1.0 and math.hypot(s[1] - x, s[2] - y) < 3.0:
                return "pad_taken", (_d, m, s)
        if ns in ("job_out", "taking_off", "relieved") and near[2][3] < 55.0 and near[0] < 35.0:
            return "lander_vs_departing", near
        if after_end and any(s[4] == "waiting_home" and 40.0 < s[3] < 55.0 and _d < 40.0 for _d, m, s in others):
            return "late_spare_end", near
        return "landers_waiting", near
    if st in ("job_out", "relieved") and ns in ("landing", "pad_approach") and near[0] < 35.0:
        return "lander_vs_departing", near
    if st == "waiting_home" and 40.0 < z < 55.0 and after_end:
        return "late_spare_end", near
    if st == "in_place" and after_end:
        return "finish_stuck", near
    if st in ("riding_home", "home_corridor", "waiting_home", "relieved", "stopping"):
        return "queue_home", near
    return "other", near


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--stuck-s", type=float, default=300.0)
    ap.add_argument("--detail", action="store_true", help="one line per stuck drone")
    a = ap.parse_args()
    table = {}
    for b in a.batches:
        runs = sorted(glob.glob(f"runs/mpstme_skyquest_T9_dry_s*_{b}_s*_*"))
        cnt, runs_with, first = Counter(), Counter(), Counter()
        for d in runs:
            label = d.split("_")[6] if len(d.split("_")) > 6 else d
            ev, tel = load_run(d)
            me = [e["t_common_s"] for e in ev if e["kind"] == "mission_end"]
            kinds = set()
            for i, (n, anc) in enumerate(stuck_drones(tel, a.stuck_s)):
                k, near = classify(n, anc, tel, me[0] if me else None)
                if i == 0:
                    first[k] += 1
                cnt[k] += 1
                kinds.add(k)
                if a.detail:
                    nn = f"{near[1].split('_')[-1]} {near[2][4]} z{near[2][3]:.0f} at {near[0]:.1f} m" if near else "-"
                    print(f"{b} {label:>4} {n.split('_')[-1]:>3} stuck {anc[0]:6.0f} s {anc[4]:<13} z{anc[3]:4.0f}  "
                          f"{k:<20} nearest: {nn}")
            for k in kinds:
                runs_with[k] += 1
        table[b] = (len(runs), runs_with, first)
    ks = [k for k in KINDS if any(table[b][1][k] for b in table)]
    print("\nRuns of each batch with a stuck drone of each kind (in brackets: runs where that kind got")
    print("stuck FIRST, the likely cause):\n")
    print("| kind | fix | " + " | ".join(table) + " |")
    print("|---|---|" + "---|" * len(table))
    for k in ks:
        print(f"| {k} | {KINDS[k][0]} | " +
              " | ".join(f"{table[b][1][k]} ({table[b][2][k]})" for b in table) + " |")
    print("| runs | | " + " | ".join(str(table[b][0]) for b in table) + " |")
    print()
    for k in ks:
        print(f"- {k}: {KINDS[k][1]}")
    checks_table(a.batches)


def checks_table(batches):
    """The run checks (analysis/t9_check.py) batch by batch: how many runs failed each one, and when
    the radio chain broke (the worst hop's time, in 100 s windows). b030 (1 Dec): the relay
    look-ahead T9-178 brought a chain break at 790-850 s into 27 of 40 runs (0 of 36 before it);
    a table like this shows such a regression at once."""
    fails, breaks, n = {}, {}, {}
    for b in batches:
        fc, bc = Counter(), Counter()
        runs = sorted(glob.glob(f"runs/mpstme_skyquest_T9_dry_s*_{b}_s*_*/t9_check.json"))
        for f in runs:
            c = json.load(open(f))
            fl = {k: v for d in c.get("failures", []) for k, v in d.items()}
            for k in fl:
                fc[k] += 1
            at = (fl.get("hops") or {}).get("at")
            if at:
                w = int(at[0] // 100) * 100
                bc[f"{w}-{w + 100} s"] += 1
        fails[b], breaks[b], n[b] = fc, bc, len(runs)
    names = sorted({k for b in batches for k in fails[b]})
    print("\nRuns of each batch that FAILED each check (analysis/t9_check.py):\n")
    print("| check | " + " | ".join(batches) + " |")
    print("|---|" + "---|" * len(batches))
    for k in names:
        print(f"| {k} | " + " | ".join(f"{fails[b][k]}/{n[b]}" for b in batches) + " |")
    wins = sorted({w for b in batches for w in breaks[b]}, key=lambda w: int(w.split("-")[0]))
    print("\nRadio chain: the worst hop's time (runs per 100 s window):\n")
    print("| window | " + " | ".join(batches) + " |")
    print("|---|" + "---|" * len(batches))
    for w in wins:
        print(f"| {w} | " + " | ".join(str(breaks[b][w]) for b in batches) + " |")


if __name__ == "__main__":
    main()
