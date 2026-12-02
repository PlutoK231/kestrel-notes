#!/usr/bin/env python3
"""
run.py - the full mission program (tasks T6a, T6b; SPEC 5, 6). Runs INSIDE the simulator
container after 'uavsim up <scenario> --seed N --team mpstme_skyquest'.

    cd /workspace && source /opt/ros/humble/setup.bash
    python3 -m mission.run                        full size (the manifest's search area)
    python3 -m mission.run --profile t6a_small    small laptop flight (smaller area, <= 3 drones)
    python3 -m mission.run --plan-only [--profile P] [--manifest M]
                                                  print the plan (fleet size, launch groups,
                                                  time limit) without flying

What happens:
  1. Plan (mission/mission_plan.py): the planner picks the surveyors and relays from the
     manifest and test/params.yaml; roles go to pads so launch groups work (D22, D25);
     the mission time limit keeps every sortie within plan_fraction x T_MAX_BATTERY.
  2. Connect, measure the clock offsets, start the radio (20 Hz sim time, every tick
     stepped through even when the clock jumps), the logs, the panel, the agents.
  3. The GCS runs launch -> form -> START -> sweep -> end -> recall -> home -> land.
  4. summary.json: SPEC 13 numbers plus T6a's (closest approach in / outside the apron
     zone, connectivity from each take-off to its landing, launch and landing durations,
     sortie times).
T6b additions: the run refuses to start unless Gazebo renders on an NVIDIA GPU (CLAUDE.md
section 5), and every surveyor runs marker detection on its own camera (detect.py), each
camera processed in its own thread.
This file is the harness: it may look at every drone (logs, safety monitor, panel). The
agents may not (CLAUDE.md rule 12).
T6c (D28 e): the safety monitor has two modes (mission.yaml monitor_mode, or --monitor):
'test' logs a breach and stops the run; 'evaluation' only logs and never commands a drone.
T6e: a test-mode breach stop BRAKES every airborne drone to a stop through its own speed
governor and holds it there (brake_and_hold below). Before, every drone was put into LAND
where it was, still moving: in the T6d night that caused a 2.13 m pair and overspeed.
Other failed runs (an agent failed, the time limit) still land every drone where it is.
"""

import argparse
import collections
import json
import math
import re
import os
import sys
import threading
import time
from datetime import datetime, timezone

from mission.agents.flight import MissionRelay, MissionSurveyor
from mission.agents.ground import MissionGcs
from mission.agents.sortie import SortieRelay, SortieSurveyor
from mission.agents.sortie_gcs import SortieGcs
from mission.team_log import TeamLog
from mission.fleet import Fleet, load_manifest
from mission.logs import RunLog, open_table, state_at, summarise
from mission.mission_plan import plan_mission
from mission.panel.server import Panel
from mission.panel.status import StatusBuilder
from mission.radio import GCS, Medium, NodeStack
from mission.safety import Geofence, fence_from_config
from mission.settings import load_config, load_params, repo_path, runtime_params, separation_stop_m, fence_stop_out_m

FLYING = ("taking_off", "outbound", "descending", "on_station", "sweeping", "stopping", "waiting_home",
          "climbing", "returning", "holding", "to_pad", "giving_way", "landing", "lab_at_turn",
          "at_gate", "pad_approach", "joining")                       # T7r2


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def apply_overrides(cfg, items):
    """T6d: apply --set KEY=VALUE overrides (dotted KEY, YAML VALUE) to a loaded config.
    Every override is printed so the run's log shows what was changed."""
    import yaml
    for item in items or []:
        key, _, raw = item.partition("=")
        node, parts = cfg, key.strip().split(".")
        for p in parts[:-1]:
            if not isinstance(node.get(p), dict):
                raise SystemExit(f"--set {item}: '{p}' is not a section of mission.yaml")
            node = node[p]
        if parts[-1] not in node:
            raise SystemExit(f"--set {item}: '{key}' is not in mission.yaml (typo?)")
        node[parts[-1]] = yaml.safe_load(raw)
        print(f"config override: {key} = {node[parts[-1]]!r}", flush=True)
    if any(i.strip().startswith("layers.") for i in items or []):
        # T11: the three heights are copied into survey_alt_m etc. when the config loads; a
        # layers.* override must be copied again (in place, as every override)
        from mission.world import apply_layers
        apply_layers(cfg)
    return cfg


def apply_profile(cfg, profile):
    if profile:
        cfg = dict(cfg)
        cfg["mission"] = dict(cfg["mission"], **cfg[profile])
    return cfg


def radio_ticks(next_t, now, period, max_catch_up_s=2.0):
    """The tick times to run now (T5b fix): every tick from next_t up to now, so the radio
    steps through each 50 ms even when the sim clock jumps by more. After a jump longer than
    max_catch_up_s (a stall) it restarts from now. Returns (ticks, new next_t)."""
    if next_t is None or now - next_t > max_catch_up_s:
        return [now], now + period
    ticks = []
    while next_t <= now + 1e-9:
        ticks.append(next_t)
        next_t += period
    return ticks, next_t


def gpu_renderer(render_log, key="GL_RENDERER"):
    """What Gazebo reported for `key` (GL_RENDERER or GL_VENDOR) in its render log (the last
    such line), or None. T2: on the L4 node 'GL_RENDERER = NVIDIA L4/PCIe/SSE2' and
    'GL_VENDOR = NVIDIA Corporation'; in software mode the renderer is 'llvmpipe'."""
    path = os.path.expanduser(render_log)
    if not os.path.exists(path):
        return None
    found = None
    with open(path, errors="replace") as f:
        for line in f:
            if key in line:
                found = line.split(key, 1)[1].strip(" =:\n")
    return found


def check_gpu(gcfg):
    """(ok, message): the run may start only if Gazebo's renderer or its vendor names
    gcfg['must_contain'] (a T4 reports 'Tesla T4' as renderer and 'NVIDIA Corporation' as
    vendor) and the renderer is not a software one (llvmpipe)."""
    if not gcfg["required"]:
        return True, "GPU check switched off in mission.yaml"
    r = gpu_renderer(gcfg["render_log"])
    v = gpu_renderer(gcfg["render_log"], "GL_VENDOR")
    if r is None:
        return False, f"no GL_RENDERER line in {gcfg['render_log']} (is the simulator up?)"
    want = gcfg["must_contain"].lower()
    if "llvmpipe" in r.lower() or not (want in r.lower() or want in (v or "").lower()):
        return False, (f"renderer is '{r}' (vendor '{v}'), not {gcfg['must_contain']}: "
                       "camera images would be drawn on the CPU")
    return True, f"renderer: {r}; vendor: {v}"


class HarnessMonitor:
    """The harness's all-seeing safety monitor (it reads every drone's position, which no
    agent may). D28 e, two modes:
      test        a breach is logged and should_stop becomes True: the runner stops the run
                  and lands every drone where it is (development: stop and look);
      evaluation  a breach is only logged; should_stop stays False and the monitor never
                  commands a drone (organisers' runs: landing everyone in the forest is a
                  simulator shortcut and would itself be dangerous).
    check() returns the new breaches: airborne pairs closer than R_SAFE, an airborne drone
    closer than parked_min_m to a parked one, and geofence exits."""

    def __init__(self, mode, r_safe, parked_min_m, airborne_above_m, fence, stop_within_m=None,
                 fence_stop_out_m=None):
        if mode not in ("test", "evaluation"):
            raise ValueError(f"mission.monitor_mode must be 'test' or 'evaluation', not {mode!r}")
        self.mode, self.r_safe, self.parked_min, self.air, self.fence = mode, r_safe, parked_min_m, airborne_above_m, fence
        # D57 c: None = the old rule (test mode stops at the first breach of any kind). A number:
        # a SEPARATION breach stops a test-mode run only if the pair comes closer than this
        # (simulator 5 m; dry runs 0 = never); the run goes on and logs every breach, and still
        # FAILS. Geofence exits still stop a test-mode run at once.
        self.stop_within = None if stop_within_m is None else float(stop_within_m)
        # T9-97: with stop_within_m set, a geofence exit is also an episode (logged once, its
        # furthest distance kept) and stops the run only beyond fence_stop_out_m outside
        # (None = at once, as before). The run still FAILS.
        self.fence_stop_out = None if fence_stop_out_m is None else float(fence_stop_out_m)
        self.fence_open = {}
        self.breaches = []
        self.open = {}            # D57 c: pair -> the breach episode going on now
        self.ended = []
        self.episodes = []        # every ended episode (kept for summary.json)
        self._stop = False

    @property
    def should_stop(self):
        if self.mode != "test":
            return False
        return bool(self.breaches) if self.stop_within is None else self._stop

    def check(self, positions, now):
        """positions: {name: (x, y, z)}. Returns the breaches found now (also kept).
        Separation: with stop_within_m set, a pair is reported once when it goes inside (an
        episode); its closest distance and time are kept and reported by pop_ended()."""
        new = []
        names = list(positions)
        inside = set()
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                pa, pb = positions[a], positions[b]
                if pa[2] <= self.air and pb[2] <= self.air:
                    continue
                d = math.dist(pa, pb)
                limit = self.r_safe if (pa[2] > self.air and pb[2] > self.air) else self.parked_min
                if d < limit:
                    if self.stop_within is None:
                        new.append(("separation", a, b, round(d, 2), round(now, 2)))
                        continue
                    inside.add((a, b))
                    ep = self.open.get((a, b))
                    if ep is None:
                        self.open[(a, b)] = {"a": a, "b": b, "limit_m": limit, "start": round(now, 2),
                                             "min_m": round(d, 2), "at": round(now, 2)}
                        new.append(("separation", a, b, round(d, 2), round(now, 2)))
                    elif d < ep["min_m"]:
                        ep.update(min_m=round(d, 2), at=round(now, 2))
                    if d < self.stop_within:
                        self._stop = True
        for k in [k for k in self.open if k not in inside]:
            ep = self.open.pop(k)
            ep["end"] = round(now, 2)
            self.ended.append(ep)
            self.episodes.append(ep)
        outside = set()
        for n, p in positions.items():
            v = self.fence.violation(*p) if p[2] > self.air else None
            if not v:
                continue
            if self.stop_within is None or self.fence_stop_out is None:
                new.append(("geofence", n, v, round(now, 2)))
                self._stop = True
                continue
            outside.add(n)
            out_m = self.fence.outside_m(*p) if hasattr(self.fence, "outside_m") else _outside_m(v)
            ep = self.fence_open.get(n)
            if ep is None:
                self.fence_open[n] = {"a": n, "b": "geofence", "start": round(now, 2), "max_out_m": round(out_m, 2),
                                      "at": round(now, 2), "xy": [round(p[0], 1), round(p[1], 1)]}
                new.append(("geofence", n, v, round(now, 2)))
            elif out_m > ep["max_out_m"]:
                ep.update(max_out_m=round(out_m, 2), at=round(now, 2), xy=[round(p[0], 1), round(p[1], 1)])
            if out_m > self.fence_stop_out:
                self._stop = True
        for n in [n for n in self.fence_open if n not in outside]:
            ep = self.fence_open.pop(n)
            ep["end"] = round(now, 2)
            self.ended.append(ep)
            self.episodes.append(ep)
        self.breaches.extend(new)
        return new

    def pop_ended(self):
        """Breach episodes that ended since the last call (D57 c)."""
        out, self.ended = self.ended, []
        return out

    def close_all(self, now):
        """At the end of the run: the episodes still open."""
        for k in list(self.fence_open):
            ep = self.fence_open.pop(k)
            ep["end"] = round(now, 2)
            self.ended.append(ep)
            self.episodes.append(ep)
        for k in list(self.open):
            ep = self.open.pop(k)
            ep["end"] = round(now, 2)
            self.ended.append(ep)
            self.episodes.append(ep)
        return self.pop_ended()


def _outside_m(violation):
    """The metres outside from a fence violation text ('... is 0.3 m outside ...'); 0 if none."""
    m = re.search(r"is ([0-9.]+) m outside", str(violation))
    return float(m.group(1)) if m else 0.0


def brake_and_hold(fleet, agents, used, cfg, runlog):
    """The test-mode stop after a safety breach (T6e), acting AT ONCE (T6g):
      1. every airborne drone in GUIDED mode: its speed governor is taken over by the harness
         (take_over: re-anchored on the REAL drone, position and - never faster than ours -
         velocity; from then on the agent's own targets are ignored) and the first brake
         target goes out at once;
      2. only then are the agents told to stop (stop_event; we do not wait for them);
      3. every such drone keeps braking through its own governor (ceiling and accel_mps2
         respected, D28 c) until it is at rest, then holds that point for hold_s.
    T6e: the old stop waited up to 3.3 s for the agents to stop before braking, and braked
    from each governor's stored point, which pulled one drone backwards (14.85 m pair).
    Drones on the ground or already in LAND are left alone. Returns {drone: sim s to stop}."""
    bcfg, fcfg = cfg["mission"]["breach_stop"], cfg["fleet"]
    t0 = fleet.sim_time()
    active = []
    for n in used:
        t = fleet.drone(n).telemetry()
        if t.armed and t.mode == "GUIDED" and t.z > fcfg["airborne_above_m"]:
            active.append(n)
    for n in active:                          # 1. take over and brake, first of all
        agents[n].gov.take_over()
        agents[n].gov.harness_brake()
    runlog.event(t0, "breach_brake", drones=active)
    for ag in agents.values():                # 2. then stop the agents (no waiting)
        ag.stop_event.set()
    stopped, period = {}, 1.0 / fcfg["route_rate_hz"]
    while len(stopped) < len(active):         # 3. brake to rest, then hold
        end = fleet.sim_time() + period
        while fleet.sim_time() < end:
            time.sleep(0.01)
        now = fleet.sim_time()
        timed_out = now - t0 > bcfg["brake_max_s"]
        for n in active:
            if n in stopped:
                continue
            gov = agents[n].gov
            gov.harness_brake()
            sp = fleet.drone(n).telemetry().speed
            cmd = math.sqrt(sum(c * c for c in gov.velocity()))
            if (sp <= fcfg["arrive_speed_mps"] and cmd <= fcfg["settled_cmd_mps"]) or timed_out:
                gov.harness_finish()          # hold this point (zero velocity)
                stopped[n] = round(now - t0, 2)
    runlog.event(fleet.sim_time(), "breach_hold", stop_s=stopped)
    end = fleet.sim_time() + bcfg["hold_s"]
    while fleet.sim_time() < end:
        time.sleep(0.05)
    return stopped


def launch_only_schedule(plan):
    """T10 (mission.mode conductor): SwapGcs flies T7r2's launch as before, then hands over to the
    conductor at START. It needs a schedule for the launch times only: no T9 jobs (the conductor
    makes its own), START and the take-off times from the plan's model timeline."""
    from types import SimpleNamespace
    tl = plan.sorties["timeline"]["s1"]
    t0 = float(tl["start_rel"])
    return SimpleNamespace(jobs=[], t0=t0, takeoff=dict(tl["takeoff_rel"]), end_t=None, gap_s=0.0, spares={},
                           checks={}, reference=None, table=lambda: "conductor mode: no T9 swap schedule")


class LoggedDrone:
    """T7r2 (D48 i): wraps one drone handle so every MAVLink command an agent sends is also
    written to the team log (LOGGING.md 'command' records; setpoints thinned to 1 Hz). The
    agent sees the same functions as before."""

    LOGGED = {"set_guided": "COMMAND_LONG(MAV_CMD_DO_SET_MODE GUIDED)", "arm": "COMMAND_LONG(MAV_CMD_COMPONENT_ARM_DISARM)",
              "takeoff": "COMMAND_LONG(MAV_CMD_NAV_TAKEOFF)", "set_mode": "COMMAND_LONG(MAV_CMD_DO_SET_MODE)",
              "point_camera_down": "gimbal pitch (ROS topic)", "force_disarm": "COMMAND_LONG(MAV_CMD_COMPONENT_ARM_DISARM force)"}

    def __init__(self, drone, team, clock):
        self._d, self._team, self._clock = drone, team, clock

    def __getattr__(self, name):
        attr = getattr(self._d, name)
        if name == "send_target":
            def send_target(x, y, z, heading_deg, velocity=None, acceleration=None):
                r = attr(x, y, z, heading_deg, velocity=velocity, acceleration=acceleration)
                self._team.command(self._clock(), self._d.name, "SET_POSITION_TARGET_LOCAL_NED",
                                   {"enu": [x, y, z], "vel_enu": list(velocity) if velocity else None,
                                    "heading_deg": heading_deg, "sent": bool(r)}, setpoint=True)
                return r
            return send_target
        if name in self.LOGGED:
            def cmd(*a, **k):
                r = attr(*a, **k)
                self._team.command(self._clock(), self._d.name, self.LOGGED[name],
                                   {"args": list(a), "ok": bool(r)})
                return r
            return cmd
        return attr


def kill_time(spec, gcs):
    """T7r2 kill switch: the sim time a scenario kill fires, or None if not known yet.
    at: "turn" = the start of pass `pass` (the line at a turn), "middle" = halfway through it
    (the line at y = 0), a number = seconds after START. Only in sortie `sortie`."""
    k = int(spec.get("sortie", 1))
    t0 = gcs.t0s.get(k) if hasattr(gcs, "t0s") else None
    if t0 is None or gcs.k != k:
        return None
    at = spec.get("at", "middle")
    if isinstance(at, (int, float)):
        return t0 + float(at)
    i = int(spec.get("pass", 2))
    starts = gcs.sched.starts
    if i + 1 >= len(starts):
        return None
    if at == "turn":
        return t0 + starts[i]
    return t0 + starts[i] + (starts[i + 1] - starts[i]) / 2.0


def kill_target(spec, plan):
    """A scenario kill's drone name: a manifest name, relay:K or surveyor:I (plan roles)."""
    t = str(spec["target"])
    if t.lower() == "gcs":
        return GCS
    if ":" in t:
        role, i = t.split(":")
        return plan.name_of(role, int(i))
    return t


def make_kill(agents, killed, fleet, medium, runlog, team, mode):
    """T7r2 kill switch (task 2.7; panel and scenario files). Returns kill(name, why). Test
    harness only: the radio of `name` is switched off for good and (mode crash) its motors are
    stopped in the air, so it falls like a failed drone; (mode land) it LANDs where it is. Its
    agent stops (a failed drone's computer is gone). kill() returns (ok, message)."""
    def kill(name, why):
        if name not in agents or name == GCS:
            return False, f"unknown drone {name!r}"
        if name in killed:
            return False, f"{name} was already killed"
        now = fleet.sim_time()
        t = fleet.drone(name).telemetry()
        killed[name] = {"t": now, "why": why, "mode": mode, "xyz": [round(t.x, 1), round(t.y, 1), round(t.z, 1)],
                        "state": agents[name].state}
        medium.kill(name)
        ag = agents[name]
        ag.killed = True
        ag.stop_event.set()
        if mode == "crash":
            fleet.drone(name).force_disarm()
        else:
            fleet.drone(name).set_mode("LAND")
        runlog.event(now, "kill", node=name, why=why, mode=mode, state=killed[name]["state"], xyz=killed[name]["xyz"])
        team.state(now, name, "killed", task=f"kill switch ({why}): radio off, {mode}")
        log(f"KILL {name} ({why}, {mode}) at sim {now:.1f} in state {killed[name]['state']}")
        return True, f"{name}: radio off, {mode}"
    return kill



def camera_drones(used, plan):
    """The drones whose camera looks for markers: the surveyors. T7r2 camera mission (22 Nov):
    the failure spare is in `used` but has no entry in plan.roles (it gets one only if it
    replaces a relay), and plan.roles[spare] stopped the run at its start (KeyError)."""
    return [n for n in used if plan.roles.get(n, ("spare",))[0] == "surveyor"]

def conductor_mode_cfg(cfg):
    """T10 (D70): the config for mission.mode conductor: the conductor's layers and V corridor
    (mission/conductor/geometry.py); the mode itself stays "conductor" (no T9 run-time buffer, no
    T9 swap rule). corridor_shape "auto" gives the V only to mode "inflight", so it is named here,
    or the safety monitor and every drone's governor fence the +-21 m strip (Review 2: a column
    relay at x = -278 was clamped to y = -21 and stopped the run 0.1 m outside)."""
    from mission.conductor.geometry import conductor_cfg
    cfg = conductor_cfg(cfg)
    cfg["mission"] = dict(cfg["mission"], mode="conductor")
    if cfg["geofence"].get("corridor_shape", "auto") == "auto":
        cfg["geofence"] = dict(cfg["geofence"], corridor_shape="v")
    return cfg


def main(cfg=None, manifest=None, fleet=None, profile=None, recall_at=None, cameras=None, monitor=None):
    """recall_at: (sim seconds after the first launch grant) press Recall through the panel
    function (dry-run check of recall during launch). cameras: run detection on every
    surveyor's camera (default: yes for a real simulator, no for a fake fleet)."""
    cfg = apply_profile(cfg or load_config(), profile)
    if monitor:                                   # --monitor overrides mission.monitor_mode
        cfg = dict(cfg)
        cfg["mission"] = dict(cfg["mission"], monitor_mode=monitor)
    mcfg, pcfg = cfg["mission"], cfg["panel"]
    if cameras is None:
        cameras = fleet is None
    if cameras:
        ok, msg = check_gpu(mcfg["gpu_check"])
        log(f"GPU check: {msg}")
        if not ok:
            log("REFUSING TO START (CLAUDE.md section 5: camera work needs the NVIDIA GPU)")
            return 2
    params = load_params(cfg["params_file"])
    manifest = manifest or load_manifest(cfg["manifest"])
    from mission.world import apply_world
    cfg = apply_world(cfg, manifest)              # T11 item 1: the world's places from the REAL manifest
    log(f"world: forest x {cfg['world']['forest_x']}, y {cfg['world']['forest_y']}, GCS {cfg['world']['gcs_xy']}, "
        f"fence {cfg['geofence'].get('area', 'corridor')}")
    from mission.swaps import apply_inflight_layers
    apply_inflight_layers(cfg)                    # T9-58: in-flight mode's own transit layers
    conductor = mcfg.get("mode") == "conductor"
    if conductor:
        cfg = conductor_mode_cfg(cfg)
        mcfg = cfg["mission"]
        from mission.conductor.columns import resolve_or_chain
        resolve_or_chain(cfg, params, manifest, log=log)     # T11 item 3: columns for this world, or the chain
        log(f"relays: {cfg['conductor']['relays']} {cfg['conductor'].get('columns_found', '')}")
    # T7r2: plan once before connecting (refuses a bad plan early), then again with the real
    # sim time of the first take-off (sortie 2 is planned in absolute sim time, D49).
    plan = plan_mission(cfg, params, manifest, mcfg["extent_override"])
    inflight = mcfg.get("mode", "two_sortie") in ("inflight", "conductor")
    schedule = None
    if conductor:
        schedule = launch_only_schedule(plan)
    elif inflight:
        # T9 (D53): the in-flight swap schedule (minutes of search; cached on disk). Its times are
        # moved at run time by how much later START really comes (SwapGcs).
        from mission.swap_plan import plan_swap_mission
        schedule = plan_swap_mission(cfg, params, manifest, t_start=0.0, log=log,
                                     cache_dir=repo_path(os.path.join(mcfg["runs_dir"], "swap_plans")))
        log("\n" + schedule.table())

    fleet = fleet or Fleet(manifest, cfg)
    r = fleet.connect_all()
    log(r.reason)
    if not r:
        return 1
    offsets, rate = fleet.sync_clocks()
    log(f"clock offsets (s): {offsets}; sim rate {rate:.3f}")
    plan = plan_mission(cfg, params, manifest, mcfg["extent_override"],
                        t_start=fleet.sim_time() + mcfg.get("start_lead_s", 5.0))
    if conductor and cfg["conductor"].get("relays") == "columns":
        # T10 Review 2 item 2: the launch flies the column relays only (the 4th stays a spare)
        from mission.conductor.columns import launch_columns
        log(f"conductor columns: launch without {launch_columns(plan, cfg)} (spares on their pads)")
    log("plan: " + json.dumps({k: v for k, v in plan.info.items() if k not in ("timeline", "timeline_text")},
                              default=str)[:1500])
    log("\n" + plan.info["timeline_text"])

    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_dir = os.path.join(repo_path(mcfg["runs_dir"]), f"{cfg['team_name']}_{mcfg['run_tag']}_{stamp}")
    os.makedirs(run_dir)
    with open(os.path.join(run_dir, "manifest.json"), "w") as f:
        json.dump(manifest, f, indent=1)
    with open(os.path.join(run_dir, "plan.json"), "w") as f:
        json.dump(plan.info, f, indent=1, default=str)
    with open(os.path.join(run_dir, "timeline_plan.txt"), "w") as f:
        f.write(plan.info["timeline_text"] + "\n")
    used = list(plan.roles) + list(plan.spares)              # T7r2: the formation + the spare(s)
    if inflight:                                             # T9: every drone the kit spawned
        used = list(dict.fromkeys(used + [v["name"] for v in manifest["vehicles"]]))
        for v in manifest["vehicles"]:                       # (the rotation spares' pads)
            plan.spawn_pads.setdefault(v["name"], tuple(float(c) for c in v["spawn"]["enu"][:2]))
        with open(os.path.join(run_dir, "swap_schedule.txt"), "w") as f:
            f.write(schedule.table() + "\n")
        with open(os.path.join(run_dir, "swap_schedule.json"), "w") as f:
            json.dump({"jobs": [j.row() for j in schedule.jobs], "checks": schedule.checks, "t0": schedule.t0,
                       "end_t": schedule.end_t, "gap_s": schedule.gap_s,
                       "spares": {n: list(p) for n, (_k, p) in schedule.spares.items()}}, f, indent=1, default=str)

    stacks = {}

    def gps_of(node):
        if node in fleet.names:
            return fleet.drone(node).gps_time_now(), node
        heard = stacks[GCS].heard if GCS in stacks else {}
        if heard:
            last = max(heard, key=heard.get)
            if last in fleet.names:
                return fleet.drone(last).gps_time_now(), last
        return None, ""

    runlog = RunLog(run_dir, gps_of)
    team = TeamLog(run_dir, mcfg.get("team_log_command_hz", 1.0))
    runlog.event(fleet.sim_time(), "run_start", plan=plan.info, clock_offsets_s=offsets, sim_rate=rate,
                 params=params, profile=profile, cameras=bool(cameras))
    rt_params = runtime_params(params, cfg)      # D57 b: agents fly by R_SAFE + the run-time buffer
    log(f"run-time separation: R_SAFE {params['R_SAFE']} + buffer {rt_params['RUNTIME_BUFFER_M']} m "
        f"= {rt_params['R_SAFE']} m for the agents (the monitor and the checks keep {params['R_SAFE']} m)")
    medium = Medium(fleet, {GCS: plan.gcs_xyz}, cfg["radio"], params["R_COMM"], fleet.sim_time,
                    seed=mcfg["seed"], log=runlog, log_every_s=1.0 / mcfg["log_hz"])
    for n in used + [GCS]:
        stacks[n] = NodeStack(n, medium, plan.chain)
    if inflight:
        from mission.agents.swap import SwapDrone
        from mission.agents.swap_gcs import SwapGcs
        gcs = SwapGcs(stacks[GCS], plan, cfg, fleet.sim_time, runlog, rt_params, schedule,
                      wait_for_start=pcfg["enabled"] and pcfg["wait_for_start"], cameras=bool(cameras), team_log=team,
                      all_drones=used)
        if conductor:
            gcs.set_conductor(params, manifest)        # T10: the conductor decides every flight from START
    else:
        gcs = SortieGcs(stacks[GCS], plan, cfg, fleet.sim_time, runlog, rt_params,
                        wait_for_start=pcfg["enabled"] and pcfg["wait_for_start"], cameras=bool(cameras), team_log=team)
    agents = {GCS: gcs}
    for n in used:
        if conductor:
            from mission.agents.follower import ConductorDrone
            cls = ConductorDrone                       # T10: flies its TRACKs only (no T9 rule)
        elif inflight:
            cls = SwapDrone
        else:
            cls = SortieSurveyor if plan.roles.get(n, ("spare",))[0] == "surveyor" else SortieRelay
        agents[n] = cls(n, stacks[n], plan, cfg, runlog, LoggedDrone(fleet.drone(n), team, fleet.sim_time), rt_params)
        agents[n].team = team
    killed = {}
    kill = make_kill(agents, killed, fleet, medium, runlog, team, mcfg.get("kill_mode", "crash"))

    # T6b: marker detection on each surveyor's OWN camera. One ROS node; each camera gets its
    # own callback group so the executor can process the cameras in parallel threads.
    ros = None
    if cameras:
        import rclpy
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        rclpy.init()
        node = rclpy.create_node("mission_cameras")
        valid_ids = manifest["targets"]["marker"]["ids"]
        surveyors = list(used) if inflight else camera_drones(used, plan)   # T9: any drone may sweep
        cam_names = {v["name"] for v in manifest["vehicles"]
                     if any(str(x.get("kind", "")).startswith("camera") for x in (v.get("capabilities") or {}).get("sensors", []))}
        surveyors = [n for n in surveyors if n in cam_names]               # (T12-47: camera-free drones have none)
        for n in surveyors:
            if getattr(agents[n].drone.info, "camera_topic", None):      # (T12-47: camera-free drones have no topic)
                agents[n].attach_camera(node, valid_ids, MutuallyExclusiveCallbackGroup())
        executor = MultiThreadedExecutor(num_threads=max(2, len(surveyors)))
        executor.add_node(node)
        ros = (rclpy, node, executor, threading.Thread(target=executor.spin, daemon=True, name="cameras"))
        ros[3].start()
        log(f"cameras: detection on {len(surveyors)} surveyors")

    stop = threading.Event()
    loop = {"radio_ticks": 0, "radio_busy_s": 0.0, "radio_busy_max_s": 0.0}

    def radio_loop():
        period, next_t = 1.0 / cfg["radio"]["tick_hz"], None
        while not stop.is_set():
            now = fleet.sim_time()
            if now is not None:
                ticks, next_t = radio_ticks(next_t, now, period)
                for t in ticks:
                    t1 = time.perf_counter()
                    medium.advance(t)
                    dt = time.perf_counter() - t1
                    loop["radio_ticks"] += 1
                    loop["radio_busy_s"] += dt
                    loop["radio_busy_max_s"] = max(loop["radio_busy_max_s"], dt)
            time.sleep(0.005)

    monitor = HarnessMonitor(mcfg["monitor_mode"], params["R_SAFE"], mcfg["parked_min_m"],
                             cfg["fleet"]["airborne_above_m"], fence_from_config(cfg),
                             stop_within_m=separation_stop_m(cfg), fence_stop_out_m=fence_stop_out_m(cfg))
    breaches = monitor.breaches
    monitor_mode = monitor.mode
    log(f"safety monitor mode: {monitor_mode}; separation stop: "
        f"{'first breach' if monitor.stop_within is None else ('never (logged, run continues)' if monitor.stop_within <= 0 else f'only closer than {monitor.stop_within} m')}")
    sortie = {n: None for n in used}
    rtf_samples = collections.deque(maxlen=11)
    airborne = cfg["fleet"]["airborne_above_m"]

    def rtf():
        if len(rtf_samples) < 2:
            return None
        (w0, s0), (w1, s1) = rtf_samples[0], rtf_samples[-1]
        return (s1 - s0) / (w1 - w0) if w1 > w0 else None

    def log_loop():
        period, next_t = 1.0 / mcfg["log_hz"], None
        while not stop.is_set():
            now = fleet.sim_time()
            if now is None or (next_t is not None and now < next_t):
                time.sleep(0.02)
                continue
            next_t = now + period if next_t is None or now - next_t > period else next_t + period
            tel = {n: fleet.drone(n).telemetry() for n in used}
            rtf_samples.append((time.time(), now))
            for n, t in tel.items():
                if t.armed and t.z > airborne and sortie[n] is None:
                    sortie[n] = now
                elif not t.armed:
                    sortie[n] = None
                ag = agents[n]
                runlog.row("telemetry", gps_node=n, t_common_s=now, drone=n, role=ag.role, slot=ag.index,
                           state=ag.state if n not in killed else "killed", x=t.x, y=t.y, z=t.z, vx=t.vx, vy=t.vy,
                           vz=t.vz, heading_deg=t.heading_deg, armed=int(t.armed), mode=t.mode,
                           battery_pct=round(ag.battery_pct(), 2) if hasattr(ag, "battery_pct") else None,
                           sortie_s=now - sortie[n] if sortie[n] is not None else None,
                           pack_id=ag.packs[-1] if hasattr(ag, "packs") else None,
                           **ag.gov.log_fields())
            tables_every = max(1, int(round(mcfg["log_hz"] / mcfg.get("tables_hz", mcfg["log_hz"]))))
            loop["log_ticks"] = loop.get("log_ticks", 0) + 1
            for obs, ag in (agents.items() if loop["log_ticks"] % tables_every == 0 else ()):
                onow = ag.clock()
                for subj in used:
                    if subj == obs:
                        continue
                    est = ag.table.estimate(subj, onow)
                    tt = tel[subj]
                    if est is None:
                        runlog.row("tables", gps_node=obs, t_common_s=now, observer=obs, subject=subj,
                                   true_x=tt.x, true_y=tt.y, true_z=tt.z)
                        continue
                    runlog.row("tables", gps_node=obs, t_common_s=now, observer=obs, subject=subj,
                               est_x=est[0], est_y=est[1], est_z=est[2], age_s=est[6], stale=int(est[7]),
                               true_x=tt.x, true_y=tt.y, true_z=tt.z,
                               error_m=math.dist(est[:3], (tt.x, tt.y, tt.z)))
            spread, srate = fleet.common_clock_spread()
            for n, v in spread.items():
                if n in used:
                    runlog.row("clock", gps_node=n, t_common_s=now, drone=n, offset_at_start_s=offsets[n],
                               common_minus_ref_s=v, sim_rate=srate)

    def monitor_loop():
        """Safety monitor (harness only, all-seeing): real limits, our telemetry. T6g: its own
        loop at monitor_hz of sim time (it ran at log_hz, 1 Hz in simulator runs, so a breach
        could be noticed up to 1 s late)."""
        period, next_t = 1.0 / mcfg.get("monitor_hz", mcfg["log_hz"]), None
        while not stop.is_set():
            now = fleet.sim_time()
            if now is None or (next_t is not None and now < next_t):
                time.sleep(0.01)
                continue
            next_t = now + period if next_t is None or now - next_t > period else next_t + period
            tel = {n: fleet.drone(n).telemetry() for n in used if n not in killed}   # T7r2: a killed
            new = monitor.check({n: (t.x, t.y, t.z) for n, t in tel.items()}, now)     # drone is not flying
            if new:
                runlog.event(now, "SAFETY_BREACH", mode=monitor.mode, breaches=new[:10])
            for ep in monitor.pop_ended():          # D57 c: one record per breach episode
                runlog.event(now, "SAFETY_BREACH_END", **ep)
                if monitor.should_stop:
                    stop.set()

    panel = None
    loop_stats = {}
    if pcfg["enabled"]:
        status = StatusBuilder(cfg, manifest, plan, fleet, medium, gcs, agents, sortie, rtf, loop_stats,
                               wait_for_start=pcfg["wait_for_start"])
        panel = Panel(pcfg, status, medium.set_param, gcs.request_start, gcs.request_recall,
                      runlog.images, fleet.sim_time, runlog, kill=lambda n: kill(n, "panel"))
        try:
            port = panel.start()
            log(f"control panel: http://localhost:{port}")
        except OSError as exc:
            log(f"CONTROL PANEL NOT STARTED: {exc}")
            runlog.event(fleet.sim_time(), "panel_failed", error=repr(exc))
            panel = None
            if gcs.phase == "wait_start":
                gcs.request_start(source="no_panel")

    def loop_monitor():
        every, last = pcfg["loop_report_s"], None
        while not stop.is_set():
            now = fleet.sim_time()
            cur = (now, time.time(), loop["radio_ticks"], loop["radio_busy_s"], gcs.loop_count,
                   panel.requests["status"] if panel else 0)
            if last is None:
                last = cur
            elif now - last[0] >= every:
                ds, dw, ticks = now - last[0], cur[1] - last[1], cur[2] - last[2]
                stats = {"sim_s": round(ds, 3), "wall_s": round(dw, 3), "rtf": round(ds / dw, 4),
                         "radio_ticks": ticks, "radio_ticks_per_sim_s": round(ticks / ds, 3),
                         "radio_tick_ms_mean": round(1000 * (cur[3] - last[3]) / ticks, 3) if ticks else None,
                         "radio_tick_ms_max": round(1000 * loop["radio_busy_max_s"], 3),
                         "gcs_loops_per_wall_s": round((cur[4] - last[4]) / dw, 3),
                         "panel_status_requests": cur[5] - last[5], "gcs_phase": gcs.phase,
                         "wall_end": round(cur[1], 3)}
                loop["radio_busy_max_s"] = 0.0
                loop_stats.clear()
                loop_stats.update(stats)
                runlog.event(now, "loop_rate", **stats)
                last = cur
            time.sleep(0.2)

    def recall_tester():
        """Dry-run check (task T6a run 3): press Recall through the panel's own function
        recall_at sim seconds after the launch began."""
        while not stop.is_set() and gcs.first_takeoff is None:
            time.sleep(0.05)
        while not stop.is_set() and fleet.sim_time() < gcs.first_takeoff + recall_at:
            time.sleep(0.05)
        if panel:
            code, reply = panel.press("recall")
        else:
            ok, msg = gcs.request_recall(source="test")
            code, reply = (200 if ok else 409), msg
        log(f"recall pressed during {gcs.phase}: {code} {reply}")

    def lab_radio():
        """T6j recall lab: the scripted radio disturbance, [seconds after RECALL, name, value],
        applied by the harness through radio.set_param (as the control panel does)."""
        todo = sorted(mcfg.get("lab_radio_schedule") or [], key=lambda e: e[0])
        while not stop.is_set() and gcs.stop_after is None:
            time.sleep(0.1)
        while todo and not stop.is_set():
            if fleet.sim_time() >= gcs.stop_after + float(todo[0][0]):
                _dt, name, value = todo.pop(0)
                medium.set_param(name, value)
                runlog.event(fleet.sim_time(), "lab_radio_set", name=name, value=value)
                log(f"lab disturbance: radio {name} = {value}")
            time.sleep(0.1)

    def kill_loop():
        """T7r2: the scenario's scripted kills (mission.kills), each once, at its moment."""
        todo = [dict(k) for k in (mcfg.get("kills") or [])]
        while todo and not stop.is_set():
            for spec in list(todo):
                t = kill_time(spec, gcs)
                if t is not None and fleet.sim_time() >= t:
                    todo.remove(spec)
                    if spec.get("mute_s"):
                        # T12 Review 2 item 3: silent for mute_s, then back (the drone keeps flying)
                        name = kill_target(spec, plan)
                        medium.mute(name, fleet.sim_time() + float(spec["mute_s"]))
                        runlog.event(fleet.sim_time(), "scenario_mute", node=name, seconds=float(spec["mute_s"]))
                        log(f"scenario: {name} silent for {spec['mute_s']} s")
                    else:
                        kill(kill_target(spec, plan), f"scenario {spec}")
            time.sleep(0.05)

    def radio_schedule_loop():
        """T7r2 lab: scripted radio changes [[sim s after the first take-off, name, value]]."""
        todo = sorted(mcfg.get("radio_schedule") or [], key=lambda e: e[0])
        while todo and not stop.is_set():
            if gcs.first_takeoff is not None and fleet.sim_time() >= gcs.first_takeoff + float(todo[0][0]):
                _dt, name, value = todo.pop(0)
                medium.set_param(name, value)
                runlog.event(fleet.sim_time(), "scenario_radio_set", name=name, value=value)
                log(f"scenario: radio {name} = {value}")
            time.sleep(0.1)

    funcs = [radio_loop, log_loop, monitor_loop, loop_monitor, kill_loop, radio_schedule_loop] \
        + ([recall_tester] if recall_at is not None else []) \
        + ([lab_radio] if mcfg.get("lab_mode") and mcfg.get("lab_radio_schedule") else [])
    threads = [threading.Thread(target=f, daemon=True, name=f.__name__) for f in funcs]
    for th in threads:
        th.start()
    for ag in agents.values():
        ag.start()

    wall0, sim0 = time.time(), fleet.sim_time()
    ok, why, last_phase = True, "done", None
    while True:
        now = fleet.sim_time()
        if gcs.phase != last_phase:
            log(f"GCS phase: {gcs.phase} at sim {now:.1f} s (wall {time.time() - wall0:.0f} s)")
            last_phase = gcs.phase
        if gcs.phase == "done":
            break
        failed = [n for n, ag in agents.items() if ag.state == "failed" and not getattr(ag, "killed", False)]
        if failed:
            ok, why = False, f"agent failed: {failed}"
            break
        if monitor.should_stop:
            ok, why = False, f"SAFETY BREACH: {breaches[:3]}"
            break
        if now - sim0 > mcfg["max_sim_s"]:
            ok, why = False, f"time limit {mcfg['max_sim_s']} sim s reached"
            break
        stop.wait(1.0)                    # T6g: wake at once when the monitor stops the run
    for ep in monitor.close_all(fleet.sim_time()):      # D57 c: episodes still open at the end
        runlog.event(fleet.sim_time(), "SAFETY_BREACH_END", **ep)
    if ok and breaches:
        # D57 c: the run flew on past its breaches (so one run shows every problem) - it FAILS
        ok, why = False, f"SAFETY BREACH (run continued, D57 c): {len(breaches)} breaches, first {breaches[:3]}"
    log(f"finished: {why}")
    breach_stop = None
    if not ok and monitor.should_stop:
        # T6e: a breach in test mode: brake and hold through the governors, do not land.
        # T6g: brake_and_hold brakes FIRST and stops the agents itself.
        breach_stop = brake_and_hold(fleet, agents, used, cfg, runlog)
        log(f"breach stop: every airborne drone braked and is holding ({breach_stop})")
    elif not ok:
        for ag in agents.values():
            ag.stop_event.set()
        for n in used:
            if fleet.drone(n).telemetry().armed:
                fleet.drone(n).set_mode("LAND")
        for n in used:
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
    camera_stats = {n: dict(ag.detector.stats, clock_offset_s=round(ag.detector.clock_offset, 4),
                            **ag.report_counts)
                    for n, ag in agents.items() if getattr(ag, "detector", None) is not None}
    if ros:
        ros[2].shutdown()
        ros[1].destroy_node()
        ros[0].shutdown()

    landed = {}
    for n in used:
        t = fleet.drone(n).telemetry()
        px, py = gcs.home_pad.get(n) or (getattr(gcs, "pad_now", {}).get(n)) or plan.spawn_pads.get(n) or (t.x, t.y)
        landed[n] = {"assigned_pad": [px, py], "distance_from_pad_m": round(math.hypot(t.x - px, t.y - py), 3),
                     "armed": t.armed, "z": round(t.z, 3), "killed": n in killed}
    if not ok and not gcs.mission_over:
        team.mission(fleet.sim_time(), "abort", note=why)
    team.close()
    runlog.close()
    extra = {"ok": ok, "end": why, "wall_s": round(wall, 1), "sim_s": round(sim, 1),
             "real_time_factor": round(sim / wall, 3), "plan": plan.info, "profile": profile,
             "end_reason": gcs.end_reason, "gcs_times": gcs.times, "t0_start": gcs.t0,
             "landed": landed, "breaches": breaches[:50], "params": params,
             "safety_holds": {n: agents[n].holds for n in used},
             "monitor_mode": monitor_mode,
             "breaches_logged": len(breaches),
             "breach_episodes": monitor.episodes[:500],          # D57 c
             "runtime_buffer_m": rt_params["RUNTIME_BUFFER_M"],   # D57 b
             "breach_stop_s": breach_stop,
             "governor": {n: dict(agents[n].gov.stats, ceiling_mps=agents[n].gov.h_max0) for n in used},
             "follow_slowed_ticks": {n: agents[n].follow_ticks for n in used},
             "queue_waits": {n: agents[n].queue_waits for n in used},      # T6g (D31 b, c)
             "calm_landing": bool(mcfg.get("calm_landing", False)),
             "recall_mode": mcfg.get("recall_mode", "queue"),                # T6h (D32)
             "trickle_order": getattr(gcs, "_trickle", None),
             "give_ways": {n: agents[n].give_ways for n in used},             # T6h (D34 b)
             "speed_loop": bool(mcfg.get("speed_loop", True)),
             # D29 (b), T6d: each surveyor's lag behind the shared schedule at every turn
             "turn_lags_m": {n: agents[n].turn_lags for n in used if hasattr(agents[n], "turn_lags")},
             "speed_loop_history": gcs.speed_history,
             "cameras": camera_stats, "reports_received": gcs.poi_rows_brief() if hasattr(gcs, "poi_rows_brief") else None,
             "clock_offsets_at_start_s": offsets,
             "relay_position_sources": {n: agents[n].source_counts for n in used
                                        if hasattr(agents[n], "source_counts")},
             # ----- T7r2 -----
             "sorties": gcs.sortie_times, "first_takeoffs": gcs.first_takeoffs, "t0s": gcs.t0s,
             "mission_over": gcs.mission_over, "lost": gcs.lost, "replaced": gcs.replaced, "killed": killed,
             "gate_waits": {n: getattr(agents[n], "gate_waits", 0) for n in used},
             "relay_respace": {n: agents[n].respace for n in used if hasattr(agents[n], "respace")},
             "packs": {n: agents[n].packs for n in used if hasattr(agents[n], "packs")},
             "reports_meta": gcs.reports_meta, "team_log_counts": team.counts,
             "plan_timeline": plan.info["timeline"]}
    summary = summarise(run_dir, medium.summary(), FLYING, airborne, extra)
    with open(os.path.join(run_dir, "summary.json"), "w") as f:
        json.dump(summary, f, indent=1, default=str)
    log(f"summary: {json.dumps(summary, default=str)[:2500]}")
    try:                                          # T7r2: the acceptance checks from our own logs
        from analysis.t7r2_check import check_run
        res = check_run(run_dir)
        log("T7r2 check: " + ("PASS" if res["pass"] else "FAIL") + " " + json.dumps(res["failures"])[:1500])
    except Exception as exc:                      # never lose a run's summary over the check
        log(f"T7r2 check failed to run: {exc!r}")
    log(f"run folder: {run_dir}")
    fleet.close()
    return 0 if ok else 1


def t6a_numbers(run_dir, plan, cfg, params):
    """T6a additions to summary.json, from OUR logs (the kit-log versions are in
    analysis/t6a_check.py)."""
    import csv
    tele = list(csv.DictReader(open_table(run_dir, "telemetry")))
    evs = [json.loads(line) for line in open(os.path.join(run_dir, "events.jsonl"))]
    air = cfg["fleet"]["airborne_above_m"]
    by_t = collections.defaultdict(list)
    for r in tele:
        by_t[r["t_common_s"]].append(r)
    best = {"apron_zone": (math.inf, None, None), "elsewhere": (math.inf, None, None)}
    for t, rows in by_t.items():
        for i in range(len(rows)):
            for j in range(i + 1, len(rows)):
                a, b = rows[i], rows[j]
                pa = (float(a["x"]), float(a["y"]), float(a["z"]))
                pb = (float(b["x"]), float(b["y"]), float(b["z"]))
                if pa[2] <= air and pb[2] <= air:
                    continue
                d = math.dist(pa, pb)
                zone = "apron_zone" if plan.in_apron_zone(*pa) and plan.in_apron_zone(*pb) else "elsewhere"
                if d < best[zone][0]:
                    best[zone] = (d, float(t), (a["drone"], b["drone"]))
    closest = {k: {"metres": round(v[0], 3) if v[1] is not None else None, "t": v[1], "pair": v[2]}
               for k, v in best.items()}
    # Connectivity from each drone's take-off to its landing.
    take = {e["node"]: e["t_common_s"] for e in evs if e["kind"] == "takeoff"}
    land = {e["node"]: e["t_common_s"] for e in evs if e["kind"] == "landed"}
    conn = collections.defaultdict(lambda: [0, 0])
    with open_table(run_dir, "connectivity") as f:
        for r in csv.DictReader(f):
            n, t = r["drone"], float(r["t_common_s"])
            if n in take and t >= take[n] and t <= land.get(n, math.inf):
                conn[n][1] += 1
                conn[n][0] += int(r["path_to_gcs"] == "1")
    on_station = {}
    for e in evs:
        if e["kind"] == "state" and e.get("state") == "on_station" and e["node"] not in on_station:
            on_station[e["node"]] = e["t_common_s"]
    recall = next((e["t_common_s"] for e in evs if e["kind"] == "command_sent" and e.get("cmd") == "RECALL"), None)
    return {
        "closest_approach": closest,
        "connectivity_takeoff_to_landing": {n: {"samples": c[1], "share": round(c[0] / c[1], 4) if c[1] else None}
                                            for n, c in sorted(conn.items())},
        "launch_duration_s": round(max(on_station.values()) - min(take.values()), 1) if on_station and take else None,
        "landing_duration_s": round(max(land.values()) - recall, 1) if land and recall else None,
        "recall_t": recall,
        "sortie_s": {n: round(land[n] - take[n], 1) for n in take if n in land},
        "sortie_cap_s": plan.info["sortie_cap_s"],
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="UAV-X full mission")
    ap.add_argument("--profile", choices=["t6a_small", "recall_lab"])
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--manifest", help="manifest file (default: mission.yaml 'manifest')")
    ap.add_argument("--no-cameras", action="store_true", help="no detection (and no GPU check)")
    ap.add_argument("--monitor", choices=["test", "evaluation"],
                    help="safety monitor mode (D28 e; default mission.yaml monitor_mode). The organisers' "
                         "runs use 'evaluation': the monitor only logs")
    ap.add_argument("--entry", default=None,
                    help="one of mission.yaml's `entries` (e.g. inflight_1km): its pads, mode and settings; also UAVX_ENTRY")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="T6d: override one mission.yaml value for this run only, e.g. "
                         "--set mission.seed=12 (dotted path; VALUE is read as YAML). The overnight "
                         "queue (tools/batch/) uses it so mission.yaml itself never changes")
    a = ap.parse_args()
    if a.plan_only:
        c = apply_profile(load_config(), a.profile)
        man = load_manifest(a.manifest or c["manifest"])
        from mission.world import apply_world
        c = apply_world(c, man)
        p = plan_mission(c, load_params(c["params_file"]), man, c["mission"]["extent_override"])
        print(json.dumps(p.info, indent=1, default=str))
        sys.exit(0)
    from mission.settings import apply_entry
    base = apply_overrides(apply_entry(load_config(), a.entry), a.set)
    sys.exit(main(cfg=base, profile=a.profile, manifest=load_manifest(a.manifest) if a.manifest else None,
                  cameras=False if a.no_cameras else None, monitor=a.monitor))
