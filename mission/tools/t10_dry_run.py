#!/usr/bin/env python3
"""
t10_dry_run.py - the T10 dry-run harness (task T10 part B item 5; Dev 2).

Dev 1's conductor (mission/conductor/) at the GCS, and every drone flown by the fake autopilot
(mission/tools/vec_ap.py: the T6c model of mission/tools/fake_autopilot.py, vectorised, equal to
1e-13 m) from the TRACKs it receives, through Dev 2's Follower (mission/agents/follower.py) - the
same code the drones run in the mission. Full size (24 drones), sim time only (no wall clock),
about 1-2 minutes per seed, so many seeds run side by side (--seeds 1-8 --jobs 8).

What happens between them (each part named after the acceptance's disturbance):
  * TRACK: one per drone per sim second, the 94-byte message of mission/messages.py (encoded and
    decoded, so the follower gets points rounded to 0.1 m). Lost with probability --loss (the
    "10 % TRACK loss" case), plus per hop at --ber: a fragment of 134 B (94 + 40 header) is lost
    with PER = 1 - (1 - BER)^(8 * 134) and re-sent after 50 ms (radio.py's ack time-out), given up
    after the 6 s the TRACK covers. Hops = ceil(distance to the GCS / 95 m). Latency 5 ms per hop.
  * HEARTBEAT: the conductor hears every drone's real position 5 times a second (with the same
    BER loss), plus ready / landed / track_seq / track_err_m.
  * ARM: a drone told to arm reports READY after --prep (8-16 s, uniform).
  * LAND: from the LAND flag the drone descends in LAND mode; touchdown after --land (12-20 s).
  * CPA brake: every drone checks every other heard drone 10 times a second (CpaBrake); a firing
    brakes it to a hover and is counted (acceptance: 0).

The checker (analysis/t10_check.py) runs on the REALISED 10 Hz positions afterwards.

    python -m mission.tools.t10_dry_run --seed 4 [--loss 0.10] [--ber 1e-4] [--set conductor.x=y ...]
    python -m mission.tools.t10_dry_run --seeds 1-8 --jobs 8 --out runs/t10/dry/b001
    python -m mission.tools.t10_dry_run --full 2600 --seed 1 --speedup 1.5   (the threaded mission, run.py)
Prints one JSON line per seed (and writes <out>/seed_<n>.json with the realised flight's checks).
"""
import argparse
import json
import math
import os
import random
import sys
import time

import numpy as np

from mission.agents.follower import CpaBrake, Follower, Pilot
from mission.messages import decode_track, encode_track

PHYS_DT = 0.02          # fake autopilot integration step (mission.yaml fake_drone.physics_step_s)
CTRL_HZ = 10.0          # follower rate
HB_HZ = 5.0             # heartbeat rate


def per(ber, nbytes):
    return 1.0 - (1.0 - ber) ** (8 * nbytes)


class Link:
    """TRACK / HEARTBEAT delivery between the GCS and one drone (see the module docstring)."""

    def __init__(self, rng, loss, ber, hop_m=95.0):
        self.rng, self.loss, self.ber, self.hop_m = rng, loss, ber, hop_m
        self.p_frag = per(ber, 94 + 40)
        self.p_hb = per(ber, 80 + 40)

    def track_delay(self, dist):
        """Seconds until a TRACK arrives, or None if it is lost / given up."""
        if self.rng.random() < self.loss:
            return None
        hops = max(1, math.ceil(dist / self.hop_m))
        t = 0.0
        for _ in range(hops):
            t += 0.005
            while self.rng.random() < self.p_frag:      # re-sent after the ack time-out
                t += 0.05
                if t > 6.0:
                    return None
        return t

    def hb_ok(self):
        return self.rng.random() >= self.p_hb


def build(sets, params_over=None, entry=None):
    from mission.conductor import Conductor
    from mission.conductor.geometry import build_planner
    from mission.run import apply_overrides
    from mission.settings import load_config, load_params
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = load_config()
    from mission.settings import apply_entry
    apply_entry(cfg, entry)                      # (T12 Review 5 item 2: --entry inflight_1km / UAVX_ENTRY)
    apply_overrides(cfg, list(sets))
    params = dict(load_params(cfg["params_file"]), **{k: v for k, v in (params_over or {}).items() if v is not None})
    man = kit_manifest(int(cfg["conductor"].get("dry_drones") or 24))   # (T12-6: more drones on Dev 3's pad layout, UAVX_PADS)
    from mission.world import apply_world
    cfg = apply_world(cfg, man)          # T11: the world's places again, after the --set overrides
    sp, spares, cfg = build_planner(cfg, params, man)
    return Conductor(sp, spares, cfg, params, man, log=None), cfg, params


def run(c, cfg, params, seed=1, loss=0.02, ber=1e-5, prep=(8.0, 16.0), land=(12.0, 20.0), start_at=None,
        stop_at=None, verbose=False, brakes=None, kills=None, silences=None, outages=None, stalls=None,
        deafs=None, deaf_every=None):
    """Fly one mission. Returns the realised history and counters.
    brakes: [(name or its last 2 characters, from sim s, seconds)] - force a drone to brake there
    (Review 2 item 1c's test: it must come back on a re-timed track, never above 10 m/s)."""
    from mission.fleet import SpeedGovernor
    from mission.messages import as_sent
    from mission.tools.vec_ap import VecAutopilot
    rng = random.Random(seed)
    names = list(c.names)
    N = len(names)
    k_of = {n: k for k, n in enumerate(names)}
    gcs = np.asarray(c.geo.gcs, float)
    t = float(start_at if start_at is not None else math.ceil(c.t_start) + 30.0)
    t_start = t
    P0 = np.array([c.R[n][c.i(t)] for n in names], float)
    fcfg = dict(cfg["fake_drone"])
    ap = VecAutopilot(P0, fcfg)
    on_ground = P0[:, 2] <= 0.5
    # T12-11: the run starts in the middle of the mission, so the drones start with the speed their
    # tracks have there (in the 1 km world the line is in mid-sweep at t_start + 30: starting it from
    # rest put every worker 13 m behind for the first half minute)
    i0_ = c.i(t)
    V0 = np.array([(c.R[n][min(i0_ + 1, c.n - 1)] - c.R[n][i0_]) / c.g.dt for n in names], float)
    ap.v[~on_ground] = V0[~on_ground]
    ap.active = ~on_ground
    fol = {n: Follower(n, on_ground=bool(on_ground[k_of[n]])) for n in names}
    for n in names:
        if not on_ground[k_of[n]]:
            # the formation is in the air at the start: hand it the track it is on
            i0 = c.i(t)
            fol[n].on_track(dict(seq=0, t_start=float(c.ts[i0]), dt=float(c.g.dt), points=c.R[n][i0:i0 + 13].copy(),
                                 arm=False, land_k=None))
    cc = cfg.get("conductor", {})
    for n in names:
        fol[n].slow_tail = bool(cc.get("slow_tail", False))
    links = {n: Link(random.Random(rng.random()), loss, ber) for n in names}
    cpa = {n: CpaBrake(float(params["R_SAFE"]), path_err_m=float(cc.get("cpa_path_err_m", 3.0)),
                       brake_mps2=float(cc.get("cpa_brake_mps2", 4.0)), gain_m=float(cc.get("cpa_gain_m", 0.5))) for n in names}
    pilot = {n: Pilot(fol[n], cpa[n], hold_m=float(cc.get("hold_m", 8.0)), resume_m=float(cc.get("resume_m", 4.0)),
                      work_alt=float(cfg["survey_alt_m"]) if not cc.get("workers_hold", False) else None,
                      worker_band_m=float(cc.get("worker_band_m", 6.0)))
             for n in names}
    # Review 2 item 1a: every target goes through the mission's own speed governor (10 m/s 3D
    # cap, acceleration limits, fence clamp), as ConductorDrone sends it
    clock = [t]
    govs = {}
    for n in names:
        drv = _GovDrone(ap, k_of[n])
        g = SpeedGovernor.from_config(drv, lambda: clock[0], cfg)
        g.set_vertical_limits(speed_mps=float(cc.get("vertical_max_mps", 5.0)),
                              accel_mps2=float(cc.get("vertical_accel_mps2", 2.5)))
        govs[n] = (g, drv)
    forced = [(next(m for m in names if m == b[0] or m.endswith(b[0])), float(b[1]), float(b[2])) for b in (brakes or [])]
    # T12 Review 2 items 3-4, the disturbances:
    #   kills    [(name, t)]            the drone is gone from t (ASSUMPTION: a failed UAV drops out of the
    #                                   air and the radio at once; the organisers have not said how they fail one)
    #   silences [(name, t, seconds)]   it hears nothing and is not heard, and flies on by itself
    #   outages  [(t, seconds)]         the GCS's radio is off: no TRACK goes out, no heartbeat comes in
    # A name may be a drone's (last two characters), or WHO it is at that moment: S<lane> / R<relay>
    # (the drone working there), OUT (a spare on its way out), HO (a spare within 15 s of its handover).
    # A time starting with "+" counts from the run's start.
    def _who(x, tt):
        if x[:1] in "SR" and x[1:].isdigit():
            return c.holder.get(("surveyor" if x[0] == "S" else "relay", int(x[1:])))
        if x == "OUT":
            return next((j["spare"] for j in c.jobs if j["state"] == "out" and tt < j["H"] - 30.0), None)
        if x == "HO":
            return next((j["spare"] for j in c.jobs if j["state"] == "out" and abs(tt - j["H"]) < 15.0), None)
        return next((m for m in names if m == x or m.endswith(x)), None)
    _tm = lambda v: t_start + float(str(v)[1:]) if str(v).startswith("+") else float(v)
    kills = [(str(k[0]), _tm(k[1])) for k in (kills or [])]
    silences = [(str(s[0]), _tm(s[1]), float(s[2])) for s in (silences or [])]
    outages = [(_tm(o[0]), float(o[1])) for o in (outages or [])]
    stalls = [(_tm(o[0]), float(o[1])) for o in (stalls or [])]      # T12-44: the GCS's loop stands still (no tick)
    # T12-55 (real simulator, inf_smoke3): TRACKs reach the far end of the radio chain seconds late while
    # the GCS hears those drones' heartbeats and knows nothing of it.
    #   deafs      [(who, t, seconds)]  no TRACK reaches it (its heartbeats still arrive). who: a drone, S<lane>,
    #                                   R<relay>, or E<k> = the k airborne drones furthest east at that moment
    #   deaf_every (period, seconds, k) every `period` s from the start, the k furthest east for `seconds`
    deafs = [(str(d[0]), _tm(d[1]), float(d[2])) for d in (deafs or [])]
    if deaf_every:
        P_, S_, K_ = float(deaf_every[0]), float(deaf_every[1]), int(deaf_every[2])
        deafs += [(f"E{K_}", t_start + P_ * q, S_) for q in range(1, int((c.t_end + 900.0 - t_start) / P_))]
    deaf_now = {}                                 # name -> deaf until
    from mission.conductor.clock import PlanClock
    pclock = PlanClock(c, log=lambda tt, s: c.log(tt, s))
    resolved = {}
    dead = set()
    cut_off = lambda n, tt: n in dead or any(a <= tt < a + d for a, d in outages) or \
        any(resolved.get(("s", q)) == n and a <= tt < a + d for q, (_m, a, d) in enumerate(silences))
    inbox = []                                    # (arrive_t, name, bytes)
    ready_at, landing = {}, set()
    late_lift, lift_at, late_once = float(cc.get("dry_liftoff_late_s") or 0.0), {}, set()
    hb_age, hb_old = int(round(float(cc.get("dry_heartbeat_age_s") or 0.0) * CTRL_HZ)), []   # (T12-39: heard this much later)
    hb = {n: {"t": t, "pos": tuple(P0[k_of[n]]), "vel": (0.0, 0.0, 0.0), "ready": False,
              "landed": bool(on_ground[k_of[n]]), "track_seq": -1, "track_err_m": 0.0, "path": None,
              "holding": False} for n in names}
    sorties = {n: [] for n in names}
    for n in names:
        if not on_ground[k_of[n]]:
            sorties[n].append([float(c.takeoff.get(n, t)), None])
    hist, err_hist, phase_hist, act_hist, tick_ms, speeds = [], [], [], [], [], []
    counters = dict(tracks_sent=0, tracks_lost=0, cpa_brakes=0, cpa_events=[], holds=0, hold_events=[],
                    forced_brakes=0, rewrites=0, rewrite_max_m=0.0, rewrite_events=[])
    slide_H = {}
    n_sub = int(round(1.0 / CTRL_HZ / PHYS_DT))
    t_stop = stop_at or (c.t_end + 1500.0)
    step = 0
    while t < t_stop:
        clock[0] = t
        for q, (sel, ts_, dur) in enumerate(silences):
            if ("s", q) not in resolved and t >= ts_:
                resolved[("s", q)] = _who(sel, t)
                counters.setdefault("silenced", []).append((round(t, 1), str(resolved[("s", q)])[-2:], dur))
        for q, (sel, td, dur) in enumerate(deafs):
            if ("d", q) not in resolved and t >= td:
                if sel[:1] == "E" and sel[1:].isdigit():
                    air = sorted((m for m in names if ap.active[k_of[m]] and ap.p[k_of[m], 2] > 5.0),
                                 key=lambda m: -ap.p[k_of[m], 0])[:int(sel[1:])]
                else:
                    air = [m for m in [_who(sel, t)] if m is not None]
                resolved[("d", q)] = air
                for m in air:
                    deaf_now[m] = max(deaf_now.get(m, 0.0), td + dur)
                counters["deaf"] = counters.get("deaf", 0) + len(air)
        for q, (sel, tk) in enumerate(kills):
            if ("k", q) not in resolved and t >= tk:
                n = _who(sel, t)
                if n is None:
                    if t < tk + 600.0:
                        continue                      # (nobody is that yet: wait for one)
                    resolved[("k", q)] = None
                    continue
                resolved[("k", q)] = n
                if n in dead:
                    continue
                dead.add(n)
                k = k_of[n]
                ap.active[k] = False
                ap.v[k] = 0.0
                ap.p[k, 2] = 0.0
                ap.target[k] = ap.p[k]
                landing.discard(n)
                fol[n].landed()
                if sorties[n] and sorties[n][-1][1] is None:
                    sorties[n][-1][1] = t
                counters.setdefault("killed", []).append((round(t, 1), n[-2:]))
        # ---- the conductor: once per sim second
        if step % int(CTRL_HZ) == 0 and not any(a <= t < a + d for a, d in stalls):
            c0 = time.perf_counter()
            out = pclock.tick(t, {n: dict(h) for n, h in hb.items()})
            tick_ms.append((time.perf_counter() - c0) * 1000.0)
            for n, msg in (out or {}).items():
                if cut_off(n, t) or deaf_now.get(n, 0.0) > t:
                    continue
                counters["tracks_sent"] += 1
                d = links[n].track_delay(float(np.linalg.norm(ap.p[k_of[n]] - gcs)))
                if d is None:
                    counters["tracks_lost"] += 1
                    continue
                data = encode_track(dict(msg, points=np.asarray(msg["points"], float)), k_of[n], gcs)
                inbox.append((t + d, n, data))
            slide_H = {j["spare"]: float(j["H"]) for j in c.jobs if j.get("spare") and j.get("H") is not None
                       and j.get("state") in ("out", "planned")}
            if pclock.all_down(t):
                break
        # ---- deliveries
        if inbox:
            keep = []
            for item in inbox:
                if item[0] <= t:
                    msg = decode_track(item[2], gcs)
                    f_old = fol[item[1]]
                    if f_old.track is not None and msg["seq"] > f_old.seq and not f_old.on_ground:
                        # the commit rule: a new TRACK must not move the seconds the old one already
                        # covered (beyond the 0.1 m of the int16 encoding); measure how far it does
                        old = f_old.track
                        t_end = float(old["t_start"]) + float(old["dt"]) * (min(len(old["points"]), c.K) - 1)   # (T12-57: the committed part)
                        worst = 0.0
                        for j, q in enumerate(np.asarray(msg["points"], float)):
                            tj = float(msg["t_start"]) + j * float(msg["dt"])
                            if t <= tj <= t_end:
                                worst = max(worst, float(np.linalg.norm(q - f_old.sample(tj)[0])))
                        if worst > 1.0:
                            counters["rewrites"] += 1
                            counters["rewrite_max_m"] = max(counters["rewrite_max_m"], round(worst, 1))
                            if len(counters["rewrite_events"]) < 40:
                                counters["rewrite_events"].append((round(t, 1), item[1][-2:], round(worst, 1)))
                    fol[item[1]].on_track(msg)
                else:
                    keep.append(item)
            inbox = keep
        heard_all = [(m, hb[m]["t"], hb[m]["pos"], hb[m]["vel"], hb[m]["path"], hb[m]["track_err_m"]) for m in names]
        if hb_age:
            hb_old.append(heard_all)
            heard_all = hb_old.pop(0) if len(hb_old) > hb_age else hb_old[0]
        # ---- every drone's follower, 10 Hz (the same Pilot as ConductorDrone)
        phases = [0] * N
        acts = [0] * N                                # 1 fly, 2 hold, 3 brake (CPA or forced), 4 land
        for n in names:
            k = k_of[n]
            f = fol[n]
            g, drv = govs[n]
            if n in dead:
                continue
            if n in landing:
                phases[k] = PH["LAND"]
                acts[k] = 4
                continue
            if f.on_ground:
                pos, _v, _a, mode = f.step(t)
                if mode == "idle":
                    ready_at.pop(n, None)
                    continue
                if n not in ready_at:
                    ready_at[n] = t + rng.uniform(*prep)     # arming + GUIDED on the pad
                if t >= ready_at[n]:
                    hb[n]["ready"] = True
                    hb[n]["landed"] = False
                    hb[n]["lift_missed"] = False
                if mode == "arm" or t < ready_at[n]:
                    continue
                # the track has left the ground (follower: lift-off) and the drone is ready
                # T12-39: ... but it may really leave the pad late (conductor.dry_liftoff_late_s; the
                # threaded fake takes 4.3 s against a 1.8 s lead: every drone 4 s late on its climb)
                if late_lift > 0.0 and not (late_lift > 5.0 and n in late_once):   # (over 5 s: each drone's first lift only)
                    lift_at.setdefault(n, t + late_lift)
                    if t < lift_at[n]:
                        f.on_ground = True
                        # T12-46, the drone's rule: its track is well above the take-off height: the lift is missed
                        g_ = f.sample(t)
                        if g_ is not None and g_[0][2] > float(cc.get("takeoff_alt_m", 2.0)) + 4.0:
                            f.armed = False
                            hb[n]["ready"] = False
                            hb[n]["landed"] = True
                            hb[n]["lift_missed"] = True
                            ready_at.pop(n, None)
                            lift_at.pop(n, None)
                            late_once.add(n)
                        continue
                    lift_at.pop(n, None)
                ap.active[k] = True
                ap.p[k, 2] = 0.19
                ap.v[k] = 0.0
                ap.target[k] = ap.p[k]
                g.g = None                                   # the governor starts from the drone
                sorties[n].append([t, None])
                hb[n]["ready"] = False
            heard = [h for h in heard_all if h[0] != n]
            action, pos, vel_k, acc_k, info = pilot[n].step(t, ap.p[k], ap.v[k], heard)
            if any(m == n and a <= t < a + dur for m, a, dur in forced) and action in ("fly", "hold"):
                action = "brake"
                counters["forced_brakes"] += 1
            if action == "land":
                landing.add(n)
                ap.land(k, max(0.3, float(ap.p[k, 2]) / rng.uniform(*land)))   # touchdown after --land s
                phases[k] = PH["LAND"]
                continue
            if pilot[n].holds > len([e for e in counters["hold_events"] if e[1] == n[-2:]]) and \
                    len(counters["hold_events"]) < 200:
                counters["hold_events"].append((round(t, 1), n[-2:], round(info or 0.0, 1)))
            if action == "brake" and isinstance(info, tuple):        # the CPA brake (not a forced one)
                counters["cpa_brakes"] += 1
                if len(counters["cpa_events"]) < 40:
                    L = cpa[n].last
                    counters["cpa_events"].append((round(t, 1), n[-2:], info[0][-2:], round(info[1], 1),
                                                   round(L["own_err"], 1), round(L["their_err"], 1), L["along_path"]))
            if action == "fly":
                g.send(float(pos[0]), float(pos[1]), float(pos[2]), velocity=tuple(float(x) for x in vel_k),
                       acceleration=tuple(float(x) for x in acc_k[:2]))
            else:
                g.brake()
            phases[k] = phase_of(c, n, f, t, slide_H.get(n))
            acts[k] = {"fly": 1, "hold": 2, "brake": 3}.get(action, 0)
        GovDrone_flush(ap, govs)
        for _ in range(n_sub):
            ap.step(PHYS_DT)
        # ---- touchdowns
        for n in list(landing):
            k = k_of[n]
            if ap.p[k, 2] <= 0.2:
                landing.discard(n)
                ap.active[k] = False
                ap.v[k] = 0.0
                ap.p[k, 2] = 0.0
                ap.land_rate[k] = np.nan
                ap.target[k] = ap.p[k]
                fol[n].landed()
                hb[n].update(landed=True, ready=False, track_err_m=0.0, path=None, holding=False)
                if sorties[n] and sorties[n][-1][1] is None:
                    sorties[n][-1][1] = t
        t = round(t + 1.0 / CTRL_HZ, 6)
        step += 1
        # ---- heartbeats (5 Hz): position, velocity, track_seq, track_err_m, holding and
        # (Review 2 item 1b) the next 3 s of the drone's own TRACK, as the 18 bytes carry it
        if step % int(CTRL_HZ / HB_HZ) == 0:
            for n in names:
                k = k_of[n]
                if links[n].hb_ok() and not cut_off(n, t):
                    e = fol[n].tracking_error(t, ap.p[k])
                    path = pilot[n].path_for_heartbeat(t) if n not in landing else None
                    hb[n].update(t=t, pos=tuple(float(x) for x in ap.p[k]), vel=tuple(float(x) for x in ap.v[k]),
                                 track_seq=fol[n].seq, track_err_m=round(e, 1), holding=pilot[n].holding,
                                 path=as_sent(path, gcs) if path else None)
        hist.append(ap.p.copy())
        err_hist.append([fol[n].tracking_error(t, ap.p[k_of[n]]) if not fol[n].on_ground and n not in landing else 0.0
                         for n in names])
        phase_hist.append(phases)
        act_hist.append(acts)
        speeds.append(float(np.linalg.norm(ap.v, axis=1).max()))
    for n in names:
        counters["holds"] += pilot[n].holds
    counters["cpa_withheld"] = sum(cp.withheld for cp in cpa.values())
    counters["cpa_straight_predictions"] = sum(cp.straight for cp in cpa.values())
    counters["gov_max_cmd_3d_mps"] = round(max(g.stats.get("max_cmd_3d_mps", 0.0) for g, _ in govs.values()), 2)
    counters["gov_fence_clamped"] = sum(g.stats.get("fence_clamped", 0) for g, _ in govs.values())
    counters["gov_leash"] = sum(g.stats.get("leash", 0) for g, _ in govs.values())
    counters["real_max_3d_mps"] = round(max(speeds) if speeds else 0.0, 2)
    counters["dead"] = sorted(m[-2:] for m in dead)
    return dict(names=names, t0=t_start, t1=t, dt=1.0 / CTRL_HZ, hist=np.array(hist), err=np.array(err_hist),
                phase=np.array(phase_hist, dtype=np.int8), act=np.array(act_hist, dtype=np.int8), sorties=sorties, tick_ms=tick_ms, counters=counters)


# ---- Review 2 item 1d: the flight phase of each sample (for the tracking error by phase)
PHASES = ["ground", "lift-off", "climb", "corridor", "ride", "beside", "slide", "place", "climb-out", "home",
          "descent", "LAND"]
PH = {p: i for i, p in enumerate(PHASES)}


def phase_of(c, n, f, t, H):
    """The phase of drone n at t, from the conductor's state for it and its own TRACK:
    out   -> lift-off (track under 5 m), climb (track climbing), corridor (west of the V's edge),
             slide (within 12 s before its handover time), ride (track moving), beside (waiting);
    work  -> place; home -> climb-out (track climbing) or home; descend -> descent."""
    st = c.state.get(n)
    smp = f.sample(t)
    if smp is None:
        return PH["ground"]
    p, v = smp[0], smp[1]
    if st in ("prep", "out"):
        if p[2] < 5.0:
            return PH["lift-off"]
        if v[2] > 0.5:
            return PH["climb"]
        if H is not None and H - 12.0 <= t <= H + 1.0:
            return PH["slide"]
        if p[0] < c.geo.v_ex:
            return PH["corridor"]
        return PH["ride"] if math.hypot(v[0], v[1]) > 2.0 else PH["beside"]
    if st == "work":
        return PH["place"]
    if st in ("home", "above"):
        return PH["climb-out"] if v[2] > 0.5 else PH["home"]
    if st == "descend":
        return PH["descent"]
    return PH["ground"]


class _GovDrone:
    """The speed governor's view of one fake drone: telemetry() from the vectorised autopilot,
    send_target() kept until GovDrone_flush hands every drone's target to it at once."""

    class _T:
        __slots__ = ("x", "y", "z", "vx", "vy", "vz", "speed")

    def __init__(self, ap, k):
        self.ap, self.k = ap, k
        self.target = None

    def telemetry(self):
        t = self._T()
        t.x, t.y, t.z = (float(c) for c in self.ap.p[self.k])
        t.vx, t.vy, t.vz = (float(c) for c in self.ap.v[self.k])
        t.speed = math.hypot(t.vx, t.vy)
        return t

    def send_target(self, x, y, z, heading=None, velocity=(0.0, 0.0, 0.0), acceleration=(0.0, 0.0, 0.0)):
        from mission.fleet import Result
        self.target = ((x, y, z), tuple(velocity), tuple(acceleration[:2]))
        return Result(True, "ok")


def GovDrone_flush(ap, govs):
    idx, P, V, A = [], [], [], []
    for g, drv in govs.values():
        if drv.target is None:
            continue
        p, v, a = drv.target
        drv.target = None
        idx.append(drv.k)
        P.append(p)
        V.append(v)
        A.append(a)
    if idx:
        ap.set_target(np.array(idx), np.array(P, float), np.array(V, float), np.array(A, float))


def one(seed, args):
    t0 = time.time()
    c, cfg, params = build(args.set, dict(R_COMM=args.r_comm, R_SAFE=args.r_safe, T_MAX_BATTERY=args.t_max),
                           entry=args.entry)
    r = run(c, cfg, params, seed=seed, loss=args.loss, ber=args.ber, prep=tuple(args.prep), land=tuple(args.land),
            start_at=args.start_at, stop_at=args.stop_at,
            brakes=[b.split(":") for b in (args.brake or [])],
            kills=[k.split(":") for k in (args.kill or [])], silences=[k.split(":") for k in (args.silence or [])],
            outages=[k.split(":") for k in (args.outage or [])], stalls=[k.split(":") for k in (args.stall or [])],
            deafs=[k.split(":") for k in (args.deaf or [])], deaf_every=(args.deaf_every.split(":") if args.deaf_every else None))
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
    from analysis.t10_check import check
    m = check(c, cfg, params, r)
    m.update(seed=seed, loss=args.loss, ber=args.ber, wall_s=round(time.time() - t0, 1))
    if args.out:
        os.makedirs(args.out, exist_ok=True)
        with open(os.path.join(args.out, f"seed_{seed}.json"), "w") as f:
            json.dump(m, f, indent=1, default=str)
    return m


def full(args):
    """--full: the whole threaded mission, as on the simulator but with fake drones: mission.run.main
    in mission.mode conductor (T7r2's launch, then Dev 1's conductor at the GCS, ConductorDrone on
    every drone, the radio model). The fake clock runs --speedup x real time; the GCS's conductor
    tick costs wall time, so keep it low (at 4x, 300-500 ms ticks starve the GCS: 1 Dec smoke run)."""
    from mission.run import apply_overrides, main as run_main
    from mission.settings import load_config
    from mission.tools.t5_dry_run import FakeFleet
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = load_config()
    from mission.settings import apply_entry
    apply_entry(cfg, getattr(args, "entry", None))
    apply_overrides(cfg, list(args.set))
    cfg["mission"] = dict(cfg["mission"], seed=args.seed or 1, log_hz=5.0, run_tag=f"T10_dry_s{args.seed or 1}",
                          mode="conductor", max_sim_s=float(args.full), tables_hz=1.0, kills=[], radio_schedule=[])
    sf = dict(cfg.get("safety") or {})
    cfg["safety"] = dict(sf, stop_within_m=float(sf.get("dry_stop_within_m", 0.0)))
    cfg["panel"] = dict(cfg["panel"], enabled=False)
    cfg["radio"] = dict(cfg["radio"], log_heartbeat_packets=False)
    man = kit_manifest(int(cfg["conductor"].get("dry_drones") or 24))   # (T12-6: the fleet of the batch)
    fleet = FakeFleet(man, cfg, args.speedup, max_step_wall_s=0.25)
    return run_main(cfg, man, fleet, profile=None, cameras=False)


def seeds_of(spec):
    out = []
    for part in str(spec).split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b) + 1)) if b else [int(a)]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--seeds", default="1")
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--loss", type=float, default=0.02, help="extra TRACK loss (the 10 %% case: 0.10)")
    ap.add_argument("--ber", type=float, default=1e-5)
    ap.add_argument("--prep", type=float, nargs=2, default=[8.0, 16.0])
    ap.add_argument("--land", type=float, nargs=2, default=[12.0, 20.0])
    ap.add_argument("--start-at", type=float, default=None)
    ap.add_argument("--stop-at", type=float, default=None)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--out", default=None)
    ap.add_argument("--brake", action="append", default=[], metavar="NAME:T:SECONDS",
                    help="force a drone to brake from sim T for SECONDS (Review 2 item 1c)")
    ap.add_argument("--entry", default=None, help="one of mission.yaml's `entries` (e.g. inflight_1km); also UAVX_ENTRY")
    ap.add_argument("--kill", action="append", default=[], metavar="WHO:T",
                    help="a drone is gone from sim T (+T = after the run's start). WHO: a drone (last 2 characters), "
                         "S<lane> / R<relay> (who works there then), OUT (a spare flying out), HO (a spare at its handover)")
    ap.add_argument("--silence", action="append", default=[], metavar="WHO:T:SECONDS", help="it hears nothing and is not heard")
    ap.add_argument("--stall", action="append", default=[], metavar="T:SECONDS", help="the GCS's loop stands still (T12-44)")
    ap.add_argument("--outage", action="append", default=[], metavar="T:SECONDS", help="the GCS's radio is off")
    ap.add_argument("--deaf", action="append", default=[], metavar="WHO:T:SECONDS",
                    help="no TRACK reaches it, its heartbeats still arrive (WHO may be E<k>: the k airborne drones furthest east)")
    ap.add_argument("--deaf-every", default=None, metavar="PERIOD:SECONDS:K",
                    help="every PERIOD s the K airborne drones furthest east get no TRACK for SECONDS")
    ap.add_argument("--r-comm", type=float, default=None, help="R_COMM for this run (as the organisers will change it)")
    ap.add_argument("--r-safe", type=float, default=None)
    ap.add_argument("--t-max", type=float, default=None, help="T_MAX_BATTERY, minutes (as in test/params.yaml)")
    ap.add_argument("--full", type=float, default=None, metavar="SIM_S",
                    help="the whole threaded mission (run.py, conductor mode) up to SIM_S sim seconds")
    ap.add_argument("--speedup", type=float, default=1.5, help="--full: fake clock speed")
    a = ap.parse_args()
    if a.full:
        sys.exit(full(a))
    seeds = [a.seed] if a.seed is not None else seeds_of(a.seeds)
    if a.jobs > 1 and len(seeds) > 1:
        from concurrent.futures import ProcessPoolExecutor
        with ProcessPoolExecutor(a.jobs) as ex:
            for m in ex.map(one, seeds, [a] * len(seeds)):
                print(json.dumps(m, default=str), flush=True)
    else:
        for s in seeds:
            print(json.dumps(one(s, a), default=str), flush=True)


if __name__ == "__main__":
    main()
