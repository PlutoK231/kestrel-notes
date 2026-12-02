#!/usr/bin/env python3
"""
t7r2_check.py - the T7r2 acceptance checks for one run folder, from OUR logs (dry runs and
lab runs; for simulator runs the kit's pose log adds the speed and separation numbers with
analysis/speed_check.py and the T6a kit checks). After a run only; never during one.

    python3 -m analysis.t7r2_check runs/<run folder> [--json]

Checks (task T7r2 sections 1 and 4):
  separation     airborne pairs >= R_SAFE; airborne vs parked >= parked_min_m (5.5)
  geofence       every airborne position inside the D48 c polygon, z <= z_max
  speed_cmd      the largest COMMANDED speed (governor, 3D) <= 10.0 m/s; the flown peak is
                 reported (flag above kit_log_flag_mps)
  connectivity   100 % path to the GCS for every airborne drone, take-off to landing (a killed
                 drone until its kill)
  battery        every sortie <= plan_fraction x T_MAX_BATTERY; lowest battery above 0 %
  hops           while sweeping: every chain hop (GCS - relays - west-end surveyor) <= 95 m;
                 <= 85 m in a sortie without relay failures
  pads           concurrent pad use (take-off, approach + landing) only on pads >= 24 m apart
  landed         every landing on the drone's assigned pad (within 1 m)
  sweep_window   the line sweeping from <= 1800 s until >= 1800 s + one cycle (or the
                 mission end on all markers)
  ended          the run ended cleanly (mission end logged, every drone parked)
  team_log       every LOGGING.md record valid
"""

import bisect
import collections
import csv
import gzip
import json
import math
import os
import sys

from analysis.team_log_check import check_file
from mission.safety import CorridorFence

HOME_STATES = ("landed", "swapping", "ready", "ground")
SETTLE_S = 20.0          # after a kill: the survivors re-space (hops judged after this; the gap meanwhile)
GAP_AT_TURN_S = 10.0     # acceptance 3: radio gap <= 10 s at a turn (0 s with the line within ~140 m)


def _rows(run_dir, name):
    for path in (os.path.join(run_dir, name + ".csv.gz"), os.path.join(run_dir, name + ".csv")):
        if os.path.exists(path):
            f = gzip.open(path, "rt", newline="") if path.endswith(".gz") else open(path, newline="")
            with f:
                yield from csv.DictReader(f)
            return


def _f(v):
    return float(v) if v not in ("", None) else None


def check_run(run_dir, write=True):
    plan = json.load(open(os.path.join(run_dir, "plan.json")))
    summ = json.load(open(os.path.join(run_dir, "summary.json")))
    evs = [json.loads(l) for l in open(os.path.join(run_dir, "events.jsonl"))]
    start = next(e for e in evs if e["kind"] == "run_start")
    params = start["params"]
    cfg_like = {"R_SAFE": params["R_SAFE"], "R_COMM": params["R_COMM"]}
    from mission.settings import load_config
    cfg = load_config()
    m = cfg["mission"]
    # T9 Rev 2 (D55): the fence the run itself used (plan.json, written by run.py); older run
    # folders without it get the strip from mission.yaml
    try:
        poly = json.load(open(os.path.join(run_dir, "plan.json"))).get("fence_polygon")
    except (OSError, ValueError):
        poly = None
    fence = CorridorFence(poly or cfg["geofence"]["polygon"], cfg["geofence"]["z_max"])
    air = cfg["fleet"]["airborne_above_m"]
    r_safe, parked_min = params["R_SAFE"], m["parked_min_m"]
    hop_limit = cfg["planner"]["hop_margin"] * params["R_COMM"]
    no_loss_limit = cfg["radio"]["dist_loss_start"] * params["R_COMM"]
    cap = m["plan_fraction"] * params["T_MAX_BATTERY"] * 60.0
    killed = summ.get("killed") or {}
    kill_t = {n: k["t"] for n, k in killed.items()}
    gcs = plan.get("timeline", {})
    # Two relays lost (D50): the turn rows come in from a later segment; until then 2 relays
    # cannot reach the old rows (physically). Hops and gaps are judged from that moment on.
    turns_eff = []
    t0s = summ.get("t0s") or {}
    sched = None
    for e in evs:
        if e["kind"] == "turns_go":
            from mission.sweep import LineSchedule
            k = str(e.get("sortie", 1))
            t0 = t0s.get(k, t0s.get(int(k)) if isinstance(t0s, dict) else None)
            if t0 is not None:
                rargs = (int(plan["timeline"]["cap_s"] * 4 / plan["pass_s"]) + 4, cfg["speed_mps"], cfg["accel_mps2"],
                         cfg["fleet"]["route_smoothing_s"])
                sched = LineSchedule(-221.35, plan["y_turn_m"], *rargs)
                turns_eff.append((e["t_common_s"], t0 + sched.starts[e["from_seg"]]))
    gx, gy = -365.0, 0.0
    gcs_xyz = (gx, gy, cfg["agents"]["gcs_antenna_m"])
    try:
        man = json.load(open(os.path.join(run_dir, "manifest.json")))
        gx, gy = man["gcs"]["pose_enu"][:2]
        gcs_xyz = (float(gx), float(gy), float(cfg["agents"]["gcs_antenna_m"]))
    except (OSError, KeyError):
        pass

    checks, failures = {}, []

    def result(name, ok, **info):
        checks[name] = {"pass": bool(ok), **info}
        if not ok:
            failures.append({name: info})

    # ----- telemetry pass: separation, geofence, speeds, battery, hops -----------------------
    by_t = collections.defaultdict(list)
    role_of = {}
    worst_air = (math.inf, None, None)
    worst_parked = (math.inf, None, None)
    fence_bad, cmd_max, cmd_who, fly_max, fly_who = [], 0.0, None, 0.0, None
    bat_min, bat_who = 100.0, None
    for r in _rows(run_dir, "telemetry"):
        t = float(r["t_common_s"])
        x, y, z = float(r["x"]), float(r["y"]), float(r["z"])
        n = r["drone"]
        role_of[n] = r["role"] or role_of.get(n, "")
        by_t[r["t_common_s"]].append((n, x, y, z, r["role"], r["slot"], r["state"]))
        if r["state"] == "killed" and n in kill_t and t < kill_t[n]:
            # The logger stamps a frame a few ms before the kill event's own time but may
            # already show the drone killed (dry run: row 523.844, event 523.847): the kill
            # counts from the earliest of the two, so that frame is judged as after the kill.
            kill_t[n] = t
        if z > air and r["state"] != "killed":
            bad = fence.violation(x, y, z)
            if bad and len(fence_bad) < 20:
                fence_bad.append([n, round(t, 1), bad])
            sp = math.hypot(float(r["vx"]), float(r["vy"]))
            if sp > fly_max:
                fly_max, fly_who = sp, [n, round(t, 1), r["state"]]
        if r.get("cmd_vx"):
            c = math.sqrt(sum(float(r[k]) ** 2 for k in ("cmd_vx", "cmd_vy", "cmd_vz")))
            if c > cmd_max:
                cmd_max, cmd_who = c, [n, round(t, 1), r["state"]]
        b = _f(r.get("battery_pct"))
        if b is not None and b < bat_min and r["state"] != "killed":
            bat_min, bat_who = b, [n, round(t, 1)]
    hops_max = {"no_failure": 0.0, "with_failure": 0.0}
    hop_where = {}
    sweeping_t = []
    for t, ds in by_t.items():
        tf = float(t)
        for i in range(len(ds)):
            for j in range(i + 1, len(ds)):
                a, b = ds[i], ds[j]
                if a[6] == "killed" or b[6] == "killed":
                    continue
                if a[3] <= air and b[3] <= air:
                    continue
                d = math.dist(a[1:4], b[1:4])
                if a[3] > air and b[3] > air:
                    if d < worst_air[0]:
                        worst_air = (d, tf, (a[0], b[0]))
                elif d < worst_parked[0]:
                    worst_parked = (d, tf, (a[0], b[0]))
        # chain hops while the line sweeps (every surveyor sweeping)
        alive = [d for d in ds if d[4] == "surveyor" and d[6] != "killed"]
        surv = [d for d in alive if d[6] in ("sweeping", "stopping")]
        if not surv or len(surv) < len(alive):
            continue                      # only while the whole line sweeps
        sweeping_t.append(tf)
        west = min(surv, key=lambda d: d[1])
        relays = sorted((d for d in ds if d[4] == "relay" and d[6] in ("on_station", "sweeping", "stopping",
                                                                         "waiting_home", "joining")),
                        key=lambda d: math.dist(d[1:3], gcs_xyz[:2]))
        pts = [gcs_xyz] + [d[1:4] for d in relays] + [west[1:4]]
        h = max(math.dist(p, q) for p, q in zip(pts, pts[1:]))
        failed = any(kt <= tf for kt in kill_t.values()) or len(relays) < plan["relays"]
        key = "with_failure" if failed else "no_failure"
        if any(kt <= tf < kt + SETTLE_S for kt in kill_t.values()):
            continue                      # survivors re-spacing: judged by the radio gap below
        if any(ta <= tf < tb + SETTLE_S for ta, tb in turns_eff):
            continue                      # two lost: until the new turn rows apply
        if h > hops_max[key]:
            hops_max[key] = h
            hop_where[key] = [round(tf, 1), len(relays)]
    result("separation", worst_air[0] >= r_safe - 1e-6 and worst_parked[0] >= parked_min - 1e-6,
           airborne_min_m=round(worst_air[0], 2), at=worst_air[1], pair=worst_air[2],
           parked_min_m=round(worst_parked[0], 2) if worst_parked[1] else None, parked_pair=worst_parked[2])
    result("geofence", not fence_bad, outside=fence_bad)
    flag = cfg.get("kit_log_flag_mps", 12.0)
    # (+ 1e-3: the logs keep 4 decimals; the governor caps the command at exactly 10.0)
    result("speed_cmd", cmd_max <= cfg["speed_limit_mps"] + 1e-3, max_commanded_mps=round(cmd_max, 3), at=cmd_who,
           max_flown_mps_our_telemetry=round(fly_max, 3), flown_at=fly_who, flown_flag=fly_max > flag)
    result("hops", hops_max["no_failure"] <= no_loss_limit + 1e-6 and hops_max["with_failure"] <= hop_limit + 1e-6,
           max_hop_no_failure_m=round(hops_max["no_failure"], 2), max_hop_with_failure_m=round(hops_max["with_failure"], 2),
           where=hop_where, limits_m=[no_loss_limit, hop_limit])

    # ----- events: sorties, pads, landings ------------------------------------------------------
    take = collections.defaultdict(list)
    land = collections.defaultdict(list)
    pad_use = []          # (drone, pad, t0, t1, what)
    state_t = collections.defaultdict(list)
    for e in evs:
        n = e.get("node")
        if e["kind"] == "takeoff":
            take[n].append((e["t_common_s"], tuple(e.get("pad") or ())))
        elif e["kind"] == "landed":
            land[n].append((e["t_common_s"], tuple(e.get("pad") or ()), e.get("off_pad_m")))
        elif e["kind"] == "state":
            state_t[n].append((e["t_common_s"], e["state"]))
    for n, sts in state_t.items():
        for i, (t, st) in enumerate(sts):
            nxt = sts[i + 1][0] if i + 1 < len(sts) else math.inf
            if st == "taking_off":
                pad = next((p for tt, p in take[n] if abs(tt - t) < 30), None)
                pad_use.append((n, pad, t, nxt, "take-off"))
            elif st == "pad_approach":
                end = next((tt for tt, p, _o in land[n] if tt >= t), nxt)
                pad = next((p for tt, p, _o in land[n] if tt >= t), None)
                pad_use.append((n, pad, t, end, "landing"))
    clashes = []
    # T12-2 STACKED DEPARTURES (task T12 part B 2a): a drone may lift off as soon as every other
    # airborne drone is R_SAFE + launch_stack_margin_m away (3D) from its pad, so a take-off no
    # longer "uses" its pad for the whole climb. Judged instead at the moment of lift-off (the
    # first telemetry sample above airborne_above_m in "taking_off"); the climb itself is judged
    # by the separation check like any other flight.
    stack = bool(m.get("launch_stack"))
    lift_bad = []
    if stack:
        # at lift-off, another airborne drone must be at least D51's pairing distance away (a pair
        # partner on a pad >= parallel_pad_sep_m away lifts together with us)
        need = max(r_safe, float(m["parallel_pad_sep_m"]))
        low = {}
        for tk in sorted(by_t, key=float):
            rows = by_t[tk]
            for (n, x, y, z, _role, _slot, st) in rows:
                if st == "taking_off" and z > air and low.get(n):
                    tf = float(tk)
                    pad = next((p for tt, p in take[n] if 0 <= tf - tt < 60), None)
                    if pad:
                        for (o, ox, oy, oz, _r, _s, ost) in rows:
                            if o != n and oz > air and ost != "killed":
                                d = math.dist((ox, oy, oz), (pad[0], pad[1], 0.0))
                                if d < need - 1e-6:
                                    lift_bad.append([n, "lift-off", o, ost, round(tf, 1), round(d, 1)])
                low[n] = z <= air
        clashes += lift_bad
    for i in range(len(pad_use)):
        for j in range(i + 1, len(pad_use)):
            a, b = pad_use[i], pad_use[j]
            if a[0] == b[0] or not a[1] or not b[1]:
                continue
            if stack and "take-off" in (a[4], b[4]):
                continue
            if m.get("land_stack") and "landing" in (a[4], b[4]):
                continue          # T12-4: stacked landings, judged by the separation check
            if a[2] < b[3] and b[2] < a[3] and math.dist(a[1], b[1]) < m["parallel_pad_sep_m"] - 1e-6:
                clashes.append([a[0], a[4], b[0], b[4], round(max(a[2], b[2]), 1), round(math.dist(a[1], b[1]), 1)])
    result("pads", not clashes, clashes=clashes[:20], pad_uses=len(pad_use))
    off = [[n, round(t, 1), o] for n, ls in land.items() for t, _p, o in ls if o is None or o > 1.0]
    home = plan.get("home_pads", {})
    wrong = [[n, list(p)] for n, ls in land.items() for _t, p, _o in ls if p and home.get(n) and list(p) != home[n]
             and n not in (summ.get("replaced") or {}).values()]
    result("landed", not off and not wrong, off_pad=off, not_home_pad=wrong)
    sortie_len, too_long = [], []
    for n, ts in take.items():
        ls = sorted(t for t, *_ in land.get(n, []))
        for t0, _p in ts:
            t1 = next((t for t in ls if t > t0), kill_t.get(n))
            if t1 is None:
                too_long.append([n, round(t0, 1), "never landed"])
                continue
            sortie_len.append(t1 - t0)
            if t1 - t0 > cap:
                too_long.append([n, round(t0, 1), round(t1 - t0, 1)])
    result("battery", not too_long and bat_min > 0.0, longest_sortie_s=round(max(sortie_len), 1) if sortie_len else None,
           cap_s=cap, too_long=too_long, lowest_battery_pct=round(bat_min, 2), lowest_at=bat_who)

    # ----- connectivity: every airborne interval --------------------------------------------------
    intervals = collections.defaultdict(list)
    for n, ts in take.items():
        ls = sorted(t for t, *_ in land.get(n, []))
        for t0, _p in ts:
            t1 = next((t for t in ls if t > t0), math.inf)
            if n in kill_t and kill_t[n] < t1:
                t1 = kill_t[n]
            intervals[n].append((t0, t1))
    conn = collections.defaultdict(lambda: [0, 0])
    gaps = collections.defaultdict(list)
    gap_all = collections.defaultdict(list)
    times = []
    for r in _rows(run_dir, "connectivity"):
        n, t = r["drone"], float(r["t_common_s"])
        if len(times) < 50:
            times.append(t)
        if any(a <= t <= b for a, b in intervals.get(n, [])):
            conn[n][1] += 1
            if r["path_to_gcs"] == "1":
                conn[n][0] += 1
            else:
                gap_all[n].append(t)
                if len(gaps[n]) < 10:
                    gaps[n].append(round(t, 1))
    st = sorted(set(times))
    period = min((b - a for a, b in zip(st, st[1:]) if b > a), default=0.2)
    share = {n: round(c[0] / c[1], 5) if c[1] else None for n, c in sorted(conn.items())}
    # After a kill (acceptance 3) a radio gap is allowed only right after it (<= GAP_AT_TURN_S);
    # any gap outside that window fails.
    # (The window opens one log tick BEFORE the kill: the logger may stamp a frame a few ms
    # before the kill event's own time and already show the radio off - node dry run seed
    # 102: one row at 529.0066 s, kill event 529.0103 s. Same edge as decision 62.)
    allowed = [(kt - period, kt + GAP_AT_TURN_S) for kt in kill_t.values()] + \
        [(ta, tb + SETTLE_S) for ta, tb in turns_eff]
    bad = {n: [t for t in ts if not any(a <= t <= b for a, b in allowed)] for n, ts in gap_all.items()}
    bad = {n: ts[:10] for n, ts in bad.items() if ts}
    gap_s = {}
    for kt in kill_t.values():
        ts = sorted({t for v in gap_all.values() for t in v if kt <= t <= kt + SETTLE_S})
        gap_s[round(kt, 1)] = round(ts[-1] - ts[0] + period, 2) if ts else 0.0
    # Task 3.3: a SURVEYOR killed is checked only for safety and a clean end (full surveyor
    # recovery is T6f): the cut-off eastern surveyors' radio gap is reported, not judged.
    surveyor_only = bool(kill_t) and all(role_of.get(n) == "surveyor" for n in kill_t)
    result("connectivity", not bad or surveyor_only, share=share, gap_times=dict(gaps),
           gaps_outside_kill_windows=bad, radio_gap_after_kill_s=gap_s,
           **({"note": "surveyor kill: gaps reported, not judged (task 3.3)"} if surveyor_only and bad else {}))

    # ----- the sweep window round the last marker --------------------------------------------------
    phases = [(e["t_common_s"], e.get("sortie"), e["phase"]) for e in evs if e["kind"] == "gcs_phase"]
    end_ev = next((e for e in evs if e["kind"] == "mission_end"), None)
    cycle = gcs.get("cycle_s", 0.0)
    last = m["last_marker_s"]
    sweeps = []
    for i, (t, k, ph) in enumerate(phases):
        if ph == "sweep":
            t_end = next((tt for tt, kk, pp in phases[i + 1:] if pp != "sweep"), math.inf)
            sweeps.append((t, t_end, k))
    covered = [s for s in sweeps if s[0] <= last + 1e-6 and s[1] >= last + cycle - 1e-6]
    all_found = end_ev is not None and end_ev.get("reason") == "all_markers_reported"
    # T12-6: the task's own words (T12 part B 2): "sweep the whole forest at least once after the last
    # marker appears". The line sweeps between its two turn rows, so it has passed over every y once it
    # has reached both turn rows (within 2 m) while sweeping (or "stopping": finishing its pass after
    # RECALL, camera still on, flight.py set_state) after last_marker_s. Kept beside the older,
    # stricter stand-in (sweeping from <= last until last + one cycle).
    yt = plan.get("y_turn_m")
    ys = [float(d[2]) for tk, ds in by_t.items() if float(tk) >= last
          for d in ds if d[4] == "surveyor" and d[6] in ("sweeping", "stopping")]   # (camera on until waiting_home)
    both_rows = bool(ys) and yt is not None and max(ys) >= yt - 2.0 and min(ys) <= -yt + 2.0
    result("sweep_window", bool(covered) or both_rows or (all_found and any(s[0] <= last for s in sweeps)),
           sweeps=[[round(a, 1), round(b, 1) if b < math.inf else None, k] for a, b, k in sweeps],
           need=[last, round(last + cycle, 1)], both_turn_rows_after_last=both_rows,
           y_range_after_last=[round(min(ys), 1), round(max(ys), 1)] if ys else None)
    result("ended", bool(summ.get("ok")) and end_ev is not None, end=summ.get("end"),
           mission_end=end_ev and {"t": end_ev["t_common_s"], "reason": end_ev.get("reason")})

    # ----- team log ----------------------------------------------------------------------------------
    path = os.path.join(run_dir, "team_log", "mission.jsonl")
    if os.path.exists(path):
        counts, problems = check_file(path)
        result("team_log", not problems, records=counts, problems=problems[:10])
    else:
        result("team_log", False, problems=["no team_log/mission.jsonl"])

    # ----- relay losses (information for the report) ----------------------------------------------
    losses = [{k: e.get(k) for k in ("t_common_s", "drone", "silent_s", "last_state")}
              for e in evs if e["kind"] == "drone_lost"]
    joins = [{k: e.get(k) for k in ("t_common_s", "spare", "lost", "after_s")} for e in evs
             if e["kind"] == "relay_replaced"]
    respace = [{k: e.get(k) for k in ("t_common_s", "node", "n", "was")} for e in evs if e["kind"] == "relay_respace"]
    out = {"run": os.path.basename(run_dir), "pass": not failures,
           "two_loss_turns": [{"go_t": round(a, 1), "effective_t": round(b, 1)} for a, b in turns_eff], "failures": failures, "checks": checks,
           "kills": killed, "losses": losses, "replacements": joins, "respace_events": respace[:40],
           "timeline": timeline(evs, plan)}
    if write:
        with open(os.path.join(run_dir, "t7r2_check.json"), "w") as f:
            json.dump(out, f, indent=1, default=str)
    return out


def timeline(evs, plan):
    """Task 4.6: take-off, on station, recall and landing of every drone per sortie, sortie
    lengths, the sweep windows and the report times."""
    rows = collections.defaultdict(dict)
    sortie_of = collections.defaultdict(int)
    for e in evs:
        n, k = e.get("node"), e["kind"]
        if k == "takeoff":
            sortie_of[n] = e.get("sortie", sortie_of[n] + 1)
            rows[(n, sortie_of[n])]["takeoff"] = e["t_common_s"]
        elif k == "state" and e.get("state") == "on_station" and "on_station" not in rows[(n, sortie_of[n])]:
            rows[(n, sortie_of[n])]["on_station"] = e["t_common_s"]
        elif k == "trickle_go":
            rows[(e["drone"], e.get("sortie", sortie_of[e["drone"]]))]["go_home"] = e["t_common_s"]
        elif k == "landed":
            r = rows[(n, sortie_of[n])]
            r["landed"] = e["t_common_s"]
            if "takeoff" in r:
                r["sortie_s"] = round(r["landed"] - r["takeoff"], 1)
        elif k == "kill":
            rows[(n, sortie_of[n])]["killed"] = e["t_common_s"]
    recalls = {e.get("sortie"): e["t_common_s"] for e in evs if e["kind"] == "command_sent" and e.get("cmd") == "RECALL"}
    reports = [{"id": e["report_id"], "t": e["t_common_s"], "drone": e["drone"]} for e in evs
               if e["kind"] == "report_received"]
    return {"drones": {f"{n}#{k}": {kk: round(v, 1) if isinstance(v, float) else v for kk, v in r.items()}
                       for (n, k), r in sorted(rows.items(), key=lambda x: (x[0][1], x[1].get("takeoff", 0)))},
            "recall": recalls, "reports": reports}


if __name__ == "__main__":
    res = check_run(sys.argv[1])
    if "--json" in sys.argv:
        print(json.dumps(res, indent=1, default=str))
    else:
        print(("PASS" if res["pass"] else "FAIL") + f"  {res['run']}")
        for name, c in res["checks"].items():
            info = {k: v for k, v in c.items() if k not in ("pass", "share", "records")}
            print(f"  {'ok  ' if c['pass'] else 'FAIL'} {name}: {json.dumps(info, default=str)[:300]}")
    sys.exit(0 if res["pass"] else 1)
