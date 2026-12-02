#!/usr/bin/env python3
"""
t5_formation.py - the T5 test flight: a small formation that talks ONLY through our
radio model. Runs INSIDE the simulator container after
'uavsim up mission/scenarios/t5_formation.yaml --seed N'.

    cd /workspace && source /opt/ros/humble/setup.bash
    python3 -m mission.tools.t5_formation                  (T5: scripted BER steps and recall)
    python3 -m mission.tools.t5_formation --profile t5b    (T5b: changes come from the panel)

Start the sim with our team name (D24) so the kit's own run log carries it:
    uavsim up mission/scenarios/t5_formation_3.yaml --seed N --team mpstme_skyquest

The control panel (T5b, mission/panel/) is at http://localhost:8080 while this runs.

What happens (task T5; settings in mission.yaml, block t5_formation):
  1. Plan: the full-size lane plan (mission/planner.py); the westmost `surveyors` lanes
     are used, sweeping between +-turn_y_m; `relays` relays between the GCS antenna and
     the westmost surveyor. Roles are given in manifest order: first drone = eastmost
     surveyor (launched first), relays last.
  2. Connect to every drone and measure the clock offsets (fleet.sync_clocks, SPEC 2).
  3. Start the radio (radio.py, 20 Hz sim time), the logs (logs.py) and the agents
     (agents/). From here on the agents only talk through the radio.
  4. The GCS launches the drones one at a time, floods START, the line sweeps, the
     eastmost surveyor sends a fake 15 kB report every 20 s, the BER follows
     radio_schedule, the GCS floods RECALL, and the drones land one at a time.
  5. summary.json, run.json. Then on the host: tools/sim_down.sh, then
     analysis/t5_check.py (kit-log speed, separation, geofence; report tables).

This file is the test harness: it may look at every drone (logging, safety monitor).
The agents may not (CLAUDE.md rule 12).
"""

import argparse
import collections
import json
import math
import os
import sys
import threading
import time
from datetime import datetime, timezone

from mission.agents.base import FORMED_STATES, FormationPlan
from mission.agents.gcs import GcsAgent
from mission.agents.relay import Relay
from mission.agents.surveyor import Surveyor
from mission.fleet import Fleet, load_manifest
from mission.logs import RunLog, summarise
from mission.panel.server import Panel
from mission.panel.status import StatusBuilder
from mission.planner import (chain_hops, footprint, pass_time, plan_lanes, relay_count,
                             relay_points)
from mission.radio import GCS, Medium, NodeStack
from mission.safety import Geofence, fence_from_config
from mission.settings import load_config, load_params, repo_path


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def make_plan(cfg, params, manifest):
    """The fixed T5 formation (see module docstring). Returns (plan, info for the report)."""
    tcfg, pcfg, acfg = cfg["t5_formation"], cfg["planner"], cfg["agents"]
    alt = cfg["survey_alt_m"]
    names = [v["name"] for v in manifest["vehicles"]]
    n_s, n_r = tcfg["surveyors"], tcfg["relays"]
    if len(names) != n_s + n_r:
        raise SystemExit(f"manifest has {len(names)} drones, config wants {n_s} + {n_r}")
    # Shrink the planner's search area in y (OUR config only, the world is unchanged) so
    # the turn points come out at +-turn_y_m: y_turn = ymax + e - Lf/2 (SPEC 4.3).
    _w, lf = footprint(alt, cfg["camera_hfov_rad"], pcfg["image_w_px"], pcfg["image_h_px"])
    ymax = tcfg["turn_y_m"] - pcfg["edge_see_m"] + lf / 2.0
    xmin, xmax, _y0, _y1 = manifest["roi"]["mission_extent_enu"]
    lanes = plan_lanes((xmin, xmax, -ymax, ymax), alt, cfg["camera_hfov_rad"], pcfg["image_w_px"],
                       pcfg["image_h_px"], pcfg["edge_see_m"], pcfg["strip_overlap_m"], pcfg["hop_margin"],
                       params["R_COMM"], params["R_SAFE"], pcfg["safety_extra_m"])
    gx, gy, _ = manifest["gcs"]["pose_enu"][:3]
    gcs = (float(gx), float(gy), float(acfg["gcs_antenna_m"]))
    near_x = lanes.xs[0]
    planner_relays = relay_count(gcs, near_x, lanes.y_turn, alt, pcfg["hop_margin"], params["R_COMM"])
    hops_turn = chain_hops(gcs, near_x, lanes.y_turn, n_r, alt)
    hops_rest = chain_hops(gcs, near_x, 0.0, n_r, alt)
    if min(hops_rest) < params["R_SAFE"] + pcfg["safety_extra_m"]:
        raise SystemExit(f"relay spacing {min(hops_rest):.1f} m is below R_SAFE + {pcfg['safety_extra_m']}")
    if max(hops_turn) > params["R_COMM"]:
        raise SystemExit(f"longest planned hop {max(hops_turn):.1f} m is beyond R_COMM")

    roles, lane_x = {}, {i: lanes.xs[i] for i in range(n_s)}
    order = [("surveyor", i) for i in reversed(range(n_s))] + [("relay", k) for k in reversed(range(n_r))]
    for name, role in zip(names, order):
        roles[name] = role
    pads = {v["name"]: tuple(v["spawn"]["enu"][:2]) for v in manifest["vehicles"]}
    v, a, smooth = cfg["speed_mps"], cfg["accel_mps2"], cfg["fleet"]["route_smoothing_s"]
    passes = math.ceil(tcfg["sweep_s"] / (pass_time(lanes.y_turn, v, a) + smooth)) + 3
    launch = list(names)                     # eastmost surveyor ... westmost, relays far -> near
    plan = FormationPlan(gcs_xyz=gcs, alt=alt, out_alt=cfg["transit_out_alt_m"],
                         back_alt=cfg["transit_back_alt_m"], y_turn=lanes.y_turn, roles=roles,
                         lane_x=lane_x, n_relays=n_r, pads=pads, chain=launch + [GCS],
                         launch_order=launch, home_order=list(launch), route_args=(passes, v, a, smooth),
                         hold_offset_x=acfg["holding_offset_x_m"], land_from_m=acfg["land_from_m"],
                         apron_clear_m=acfg["apron_clear_m"])
    info = {"lanes_x_full_plan": [round(x, 2) for x in lanes.xs], "lanes_used_x": [round(lane_x[i], 2) for i in range(n_s)],
            "y_turn_m": round(lanes.y_turn, 3), "planner_extent_y_m": round(ymax, 3),
            "relays_used": n_r, "relays_planner_would_choose": planner_relays,
            "relay_rest_points": [tuple(round(c, 2) for c in p) for p in relay_points(gcs, (near_x, 0.0), n_r, alt)],
            "hops_at_turn_m": [round(h, 2) for h in hops_turn], "hops_at_rest_m": [round(h, 2) for h in hops_rest],
            "roles": {n: list(r) for n, r in roles.items()}, "chain": plan.chain,
            "pass_s": round(pass_time(lanes.y_turn, v, a) + smooth, 2), "speed_mps": v}
    return plan, info


def main(cfg=None, manifest=None, fleet=None, profile=None):
    """Normal use: no arguments. The dry run (t5_dry_run.py) passes fake drones.
    profile "t5b": the t5_formation keys in mission.yaml's t5b block replace the T5 ones
    (no scripted radio changes, a long sweep: the panel changes the radio and recalls)."""
    cfg = cfg or load_config()
    tcfg = dict(cfg["t5_formation"])
    if profile:
        tcfg.update({k: v for k, v in cfg[profile].items() if k in tcfg})
    pcfg = cfg["panel"]
    params = load_params(cfg["params_file"])
    manifest = manifest or load_manifest(cfg["manifest"])
    plan, plan_info = make_plan(cfg, params, manifest)
    log(f"plan: {json.dumps(plan_info)}")

    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    task = "T5b" if profile == "t5b" else "T5"
    run_dir = os.path.join(repo_path(tcfg["runs_dir"]), f"{cfg['team_name']}_{task}_{stamp}")
    os.makedirs(run_dir)
    with open(os.path.join(run_dir, "manifest.json"), "w") as f:
        json.dump(manifest, f, indent=1)

    fleet = fleet or Fleet(manifest, cfg)
    r = fleet.connect_all()
    log(r.reason)
    if not r:
        return 1
    offsets, rate = fleet.sync_clocks()
    log(f"clock offsets (s): {offsets}; sim rate {rate:.3f}")

    # ---- radio, logs, agents --------------------------------------------------
    stacks = {}

    def gps_of(node):
        if node in fleet.names:
            return fleet.drone(node).gps_time_now(), node
        heard = stacks[GCS].heard if GCS in stacks else {}   # the GCS: the drone it last heard
        if heard:
            last = max(heard, key=heard.get)
            if last in fleet.names:
                return fleet.drone(last).gps_time_now(), last
        return None, ""

    runlog = RunLog(run_dir, gps_of)
    runlog.event(fleet.sim_time(), "run_start", plan=plan_info, clock_offsets_s=offsets, sim_rate=rate,
                 params=params)
    for n, off in offsets.items():
        runlog.event(fleet.sim_time(), "clock_offset", node=n, offset_s=off)
    medium = Medium(fleet, {GCS: plan.gcs_xyz}, cfg["radio"], params["R_COMM"], fleet.sim_time,
                    seed=tcfg["seed"], log=runlog, log_every_s=1.0 / tcfg["log_hz"])
    for n in list(fleet.names) + [GCS]:
        stacks[n] = NodeStack(n, medium, plan.chain)
    gcs = GcsAgent(stacks[GCS], plan, cfg, fleet.sim_time, runlog, tcfg["sweep_s"],
                   wait_for_start=pcfg["enabled"] and pcfg["wait_for_start"])
    east = plan.name_of("surveyor", tcfg["surveyors"] - 1)
    agents = {GCS: gcs}
    for n in fleet.names:
        role = plan.roles[n][0]
        if role == "surveyor":
            agents[n] = Surveyor(n, stacks[n], plan, cfg, runlog, fleet.drone(n), fake_reports=(n == east))
        else:
            agents[n] = Relay(n, stacks[n], plan, cfg, runlog, fleet.drone(n))

    stop = threading.Event()
    # Mission loop speed (T5b acceptance 4): radio ticks and the time each took.
    loop = {"radio_ticks": 0, "radio_busy_s": 0.0, "radio_busy_max_s": 0.0}

    def radio_loop():
        period, next_t = 1.0 / cfg["radio"]["tick_hz"], None
        while not stop.is_set():
            now = fleet.sim_time()
            if now is not None and (next_t is None or now >= next_t):
                t = time.perf_counter()
                medium.advance(now)
                dt = time.perf_counter() - t
                loop["radio_ticks"] += 1
                loop["radio_busy_s"] += dt
                loop["radio_busy_max_s"] = max(loop["radio_busy_max_s"], dt)
                next_t = now + period if next_t is None or now - next_t > period else next_t + period
            time.sleep(0.005)

    def schedule_loop():
        todo = sorted(tcfg["radio_schedule"])
        while not stop.is_set() and todo:
            if gcs.t0 is not None and fleet.sim_time() >= gcs.t0 + todo[0][0]:
                _dt, name, value = todo.pop(0)
                medium.set_param(name, value)
                log(f"radio schedule: {name} = {value}")
            time.sleep(0.05)

    fence = fence_from_config(cfg)
    breaches = []
    sortie = {n: None for n in fleet.names}       # drone -> sim time it took off (panel display)
    rtf_samples = collections.deque(maxlen=11)    # (wall, sim) once per log tick

    def rtf():
        if len(rtf_samples) < 2:
            return None
        (w0, s0), (w1, s1) = rtf_samples[0], rtf_samples[-1]
        return (s1 - s0) / (w1 - w0) if w1 > w0 else None

    def log_loop():
        """Telemetry, neighbour tables and clocks at log_hz; safety monitor."""
        period, next_t = 1.0 / tcfg["log_hz"], None
        airborne = cfg["fleet"]["airborne_above_m"]
        while not stop.is_set():
            now = fleet.sim_time()
            if now is None or (next_t is not None and now < next_t):
                time.sleep(0.02)
                continue
            next_t = now + period if next_t is None or now - next_t > period else next_t + period
            tel = {n: fleet.drone(n).telemetry() for n in fleet.names}
            rtf_samples.append((time.time(), now))
            for n, t in tel.items():
                if t.armed and t.z > airborne and sortie[n] is None:
                    sortie[n] = now
                elif not t.armed:
                    sortie[n] = None
                role, slot = plan.roles[n]
                runlog.row("telemetry", gps_node=n, t_common_s=now, drone=n, role=role, slot=slot,
                           state=agents[n].state, x=t.x, y=t.y, z=t.z, vx=t.vx, vy=t.vy, vz=t.vz,
                           heading_deg=t.heading_deg, armed=int(t.armed), mode=t.mode)
            for obs, ag in agents.items():
                onow = ag.clock()
                for subj in fleet.names:
                    if subj == obs:
                        continue
                    est = ag.table.estimate(subj, onow)
                    tt = tel[subj]
                    if est is None:
                        runlog.row("tables", gps_node=obs, t_common_s=now, observer=obs, subject=subj,
                                   true_x=tt.x, true_y=tt.y, true_z=tt.z)
                        continue
                    err = math.dist(est[:3], (tt.x, tt.y, tt.z))
                    runlog.row("tables", gps_node=obs, t_common_s=now, observer=obs, subject=subj,
                               est_x=est[0], est_y=est[1], est_z=est[2], age_s=est[6], stale=int(est[7]),
                               true_x=tt.x, true_y=tt.y, true_z=tt.z, error_m=err)
            spread, srate = fleet.common_clock_spread()
            for n, v in spread.items():
                runlog.row("clock", gps_node=n, t_common_s=now, drone=n, offset_at_start_s=offsets[n],
                           common_minus_ref_s=v, sim_rate=srate)
            # Safety monitor (task T5 'stop and ask'): separation and geofence, our telemetry.
            up = [(n, t) for n, t in tel.items() if t.z > airborne]
            for i in range(len(up)):
                for j in range(i + 1, len(up)):
                    (a, ta), (b, tb) = up[i], up[j]
                    d = math.dist((ta.x, ta.y, ta.z), (tb.x, tb.y, tb.z))
                    if d < params["R_SAFE"]:
                        breaches.append(("separation", a, b, round(d, 2), now))
            for n, t in up:
                bad = fence.violation(t.x, t.y, t.z)
                if bad:
                    breaches.append(("geofence", n, bad, now))
            if breaches:
                runlog.event(now, "SAFETY_BREACH", breaches=breaches[:10])
                stop.set()

    # ---- control panel (T5b): display + radio settings + Start/Recall to the GCS ---------
    panel = None
    loop_stats = {}
    if pcfg["enabled"]:
        status = StatusBuilder(cfg, manifest, plan, fleet, medium, gcs, agents, sortie, rtf, loop_stats,
                               wait_for_start=pcfg["wait_for_start"])
        panel = Panel(pcfg, status, medium.set_param, gcs.request_start, gcs.request_recall,
                      runlog.images, fleet.sim_time, runlog)
        try:
            port = panel.start()
            log(f"control panel: http://localhost:{port}")
            runlog.event(fleet.sim_time(), "panel_started", port=port, wait_for_start=pcfg["wait_for_start"])
        except OSError as exc:              # port taken: fly without the panel, say so loudly
            log(f"CONTROL PANEL NOT STARTED: {exc}")
            runlog.event(fleet.sim_time(), "panel_failed", error=repr(exc))
            panel = None
            if gcs.phase == "wait_start":
                gcs.request_start(source="no_panel")

    def loop_monitor():
        """Every loop_report_s sim seconds: how fast the mission loops ran, and how busy
        the panel was in that window ('loop_rate' event; T5b acceptance 4)."""
        every = pcfg["loop_report_s"]
        last = None
        while not stop.is_set():
            now = fleet.sim_time()
            cur = (now, time.time(), loop["radio_ticks"], loop["radio_busy_s"], gcs.loop_count,
                   panel.requests["status"] if panel else 0, panel.status_build_s if panel else 0.0)
            if last is None:
                last = cur
            elif now - last[0] >= every:
                ds, dw = now - last[0], cur[1] - last[1]
                ticks = cur[2] - last[2]
                stats = {"sim_s": round(ds, 3), "wall_s": round(dw, 3), "rtf": round(ds / dw, 4),
                         "radio_ticks": ticks, "radio_ticks_per_sim_s": round(ticks / ds, 3),
                         "radio_tick_ms_mean": round(1000 * (cur[3] - last[3]) / ticks, 3) if ticks else None,
                         "radio_tick_ms_max": round(1000 * loop["radio_busy_max_s"], 3),
                         "gcs_loops_per_wall_s": round((cur[4] - last[4]) / dw, 3),
                         "panel_status_requests": cur[5] - last[5],
                         "panel_status_build_ms": round(1000 * (cur[6] - last[6]), 3),
                         "gcs_phase": gcs.phase, "wall_end": round(cur[1], 3)}
                loop["radio_busy_max_s"] = 0.0
                loop_stats.clear()
                loop_stats.update(stats)
                runlog.event(now, "loop_rate", **stats)
                last = cur
            time.sleep(0.2)

    threads = [threading.Thread(target=f, daemon=True, name=f.__name__)
               for f in (radio_loop, schedule_loop, log_loop, loop_monitor)]
    for th in threads:
        th.start()
    for ag in agents.values():
        ag.start()

    # ---- wait for the mission to finish ------------------------------------------
    wall0, sim0 = time.time(), fleet.sim_time()
    limit = tcfg["max_sim_s"]
    ok, why = True, "done"
    last_phase = None
    while True:
        now = fleet.sim_time()
        if gcs.phase != last_phase:
            log(f"GCS phase: {gcs.phase} at sim {now:.1f} s (wall {time.time() - wall0:.0f} s)")
            last_phase = gcs.phase
        if gcs.phase == "done":
            break
        failed = [n for n, ag in agents.items() if ag.state == "failed"]
        if failed:
            ok, why = False, f"agent failed: {failed}"
            break
        if breaches:
            ok, why = False, f"SAFETY BREACH: {breaches[:3]}"
            break
        if now - sim0 > limit:
            ok, why = False, f"time limit {limit} sim s reached"
            break
        time.sleep(1.0)
    log(f"finished: {why}")
    if not ok:
        # Stop flying (task T5): every airborne drone lands where it is.
        for ag in agents.values():
            ag.stop_event.set()
        for n in fleet.names:
            if fleet.drone(n).telemetry().armed:
                fleet.drone(n).set_mode("LAND")
        for n in fleet.names:
            fleet.drone(n).wait_disarmed()
    time.sleep(2.0)
    wall, sim = time.time() - wall0, fleet.sim_time() - sim0
    if panel:
        panel.stop()
    stop.set()
    for ag in agents.values():
        ag.stop_event.set()
    for th in threads:
        th.join(timeout=5)

    landed = {}
    for n in fleet.names:
        t = fleet.drone(n).telemetry()
        px, py = plan.pads[n]
        landed[n] = {"distance_from_pad_m": round(math.hypot(t.x - px, t.y - py), 3), "armed": t.armed,
                     "z": round(t.z, 3)}
    extra = {"ok": ok, "end": why, "wall_s": round(wall, 1), "sim_s": round(sim, 1),
             "real_time_factor": round(sim / wall, 3), "t0_start": gcs.t0, "recall_stop_after": gcs.stop_after,
             "plan": plan_info, "clock_offsets_at_start_s": offsets, "landed": landed,
             "reports_received": len(gcs.reports), "report_repeats_at_gcs": gcs.repeats,
             "relay_position_sources": {n: ag.source_counts for n, ag in agents.items() if isinstance(ag, Relay)},
             "params": params, "radio_schedule": tcfg["radio_schedule"], "breaches": breaches,
             "profile": profile, "panel_requests": panel.requests if panel else None}
    runlog.close()
    summary = summarise(run_dir, medium.summary(), FORMED_STATES, cfg["fleet"]["airborne_above_m"], extra)
    with open(os.path.join(run_dir, "summary.json"), "w") as f:
        json.dump(summary, f, indent=1, default=str)
    log(f"summary: {json.dumps(summary, default=str)[:3000]}")
    log(f"run folder: {run_dir}")
    fleet.close()
    return 0 if ok else 1


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="T5 formation test flight")
    ap.add_argument("--profile", choices=["t5b"], help="t5b: the panel test flight (mission.yaml block t5b)")
    sys.exit(main(profile=ap.parse_args().profile))
