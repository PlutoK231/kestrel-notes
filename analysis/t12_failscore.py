"""T12 Review 2 item 3 (Dev 2): score the failure-set dry runs of one plan variant (after the runs;
reads only our own run folders).

    python analysis/t12_failscore.py runs T12F_<variant>_<commit>

For each case and seed, from the run's own t7r2_check.json, summary.json, connectivity.csv and
telemetry.csv:
  * radio s      seconds an airborne, not-killed drone had no radio path to the GCS (summed over drones)
  * worst gap s  the longest single such gap (the recovery time of the radio chain)
  * radio s outside injected  the same, without the injected silences themselves (scenario_mute: a
                 silent drone, or the GCS: every drone, for the mute's seconds + 1 s); what the
                 mission's own reaction lost. The checker's verdict still counts everything.
  * swept        the line reached both turn rows while sweeping after the last marker appeared
                 (the whole forest swept once after 1,800 s); "-" if the run never got there
  * closest m    closest airborne pair; fence = samples outside; landed = every drone landed
  * battery      flights over the limit / longest flight (s)
Markers are not scored: dry runs have no cameras.
"""
import bisect
import collections
import csv
import glob
import json
import os
import sys


def mute_windows(run):
    """[(node or None for everyone, t0, t1)] of the injected silences (events.jsonl scenario_mute)."""
    out = []
    for l in open(os.path.join(run, "events.jsonl")):
        if '"scenario_mute"' in l:
            e = json.loads(l)
            who = None if "gcs" in e["node"].lower() else e["node"]
            out.append((who, e["t_common_s"], e["t_common_s"] + e["seconds"] + 1.0))
    return out


def radio_gaps(run, killed, skip=()):
    tel = collections.defaultdict(list)
    for r in csv.DictReader(open(os.path.join(run, "telemetry.csv"))):
        tel[r["drone"]].append((float(r["t_common_s"]), float(r["z"])))
    gaps, cur, last_t, period = collections.defaultdict(float), {}, {}, 0.2
    worst = 0.0
    for r in csv.DictReader(open(os.path.join(run, "connectivity.csv"))):
        n, t = r["drone"], float(r["t_common_s"])
        if n in killed and t >= killed[n]:
            continue
        if any((w is None or w == n) and a <= t <= b for w, a, b in skip):
            continue
        ts = tel.get(n)
        if not ts:
            continue
        i = bisect.bisect_left(ts, (t, -1e9))
        z = ts[min(i, len(ts) - 1)][1]
        if z <= 2.0 or r["path_to_gcs"] == "1":
            if n in cur:
                worst = max(worst, cur.pop(n))
            continue
        dt = min(period, t - last_t.get(n, t - period))
        last_t[n] = t
        gaps[n] += dt
        cur[n] = cur.get(n, 0.0) + dt
    worst = max([worst] + list(cur.values()))
    return round(sum(gaps.values()), 1), round(worst, 1)


def main(root, prefix):
    rows = []
    for d in sorted(glob.glob(os.path.join(root, f"*_T7r2_dry_s*_{prefix}_*"))):
        if not os.path.exists(os.path.join(d, "t7r2_check.json")):
            continue
        base = os.path.basename(d)
        seed = base.split("_T7r2_dry_s")[1].split("_")[0]
        case = base.split(prefix + "_")[1].rsplit("_", 1)[0]
        c = json.load(open(os.path.join(d, "t7r2_check.json")))
        s = json.load(open(os.path.join(d, "summary.json")))
        ch = c["checks"]
        killed = {n: k["t"] for n, k in (s.get("killed") or {}).items()}
        try:
            radio_s, worst = radio_gaps(d, killed)
            mw = mute_windows(d)
            radio_x = radio_gaps(d, killed, mw)[0] if mw else radio_s
        except (OSError, ValueError):
            radio_s, worst, radio_x = None, None, None
        sw = ch.get("sweep_window", {})
        bat = ch.get("battery", {})
        tl = (c.get("timeline") or {}).get("drones", {})
        landed = bool(tl) and all(v.get("landed") is not None for k, v in tl.items() if k.split("#")[0] not in killed)
        fails = [list(f.keys())[0] for f in c.get("failures") or []]
        rows.append((case, seed, radio_s, worst, radio_x, "yes" if sw.get("pass") else "no",
                     ch.get("separation", {}).get("airborne_min_m"), len(ch.get("geofence", {}).get("outside") or []),
                     "yes" if landed else "no", len(bat.get("too_long") or []), bat.get("longest_sortie_s"),
                     s.get("end_reason") or s.get("end"), "PASS" if c["pass"] else "FAIL: " + ", ".join(fails)))
    print("| case | seed | radio s | worst gap s | radio s outside injected | swept after 1800 s | closest m | fence | landed | over battery | longest s | end | check |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for r in sorted(rows):
        print("| " + " | ".join(str(v) for v in r) + " |")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
