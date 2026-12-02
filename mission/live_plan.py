"""
live_plan.py - D67 (T9 Review 12): the GCS's LIVE PLANNER. It keeps drones in transit on the
designed plan by changing their speed, and it is written to grow into D69's receding-horizon
optimiser (T9 Review 13) without a second planner.

One CYCLE (every live.cycle_s of sim time, at the GCS):
  1. STATE       from the radio only (honest autonomy, CLAUDE.md rule 12): the GCS's neighbour
                 table (each drone's last heartbeat: position, velocity, state), its own job list
                 (who is a spare / a tired drone of which job) and the schedule shift.
  2. REFERENCE   the designed plan rebuilt once at the start (Reference): every job's spare and
                 tired-drone flight sampled every 0.5 s, and the working line's places - the same
                 tracks verify() checks (swap_plan.saved_planner).
  3. LAG         every drone in transit: where it is, matched along its planned track (position
                 AND height) -> the planned time of that point -> lag = (planned time now) - that.
  4. CANDIDATES  changes to the next minutes. Review 12: PACE(drone) = fly that drone's transit
                 faster (horizontal <= 10.0, climb and descent <= 7 m/s, 3D <= 10). Review 13 (D69)
                 step 1: HOLD(drone, s) = a spare with its JOB waits on its pad s more seconds before
                 its take-off, or a drone coming home waits s seconds over its pad before its
                 descent - the two places where waiting is always safe (on the ground; at the
                 approach height, where the drone's own pad rules already make it wait).
  5. EVALUATE    every candidate is predicted over horizon_s in dt steps: the changed drone warped
                 along its track at the faster pace, every other drone at its own current pace,
                 the line's places on the shared schedule. A candidate is REFUSED if, compared with
                 not changing it, it brings any pair closer than R_SAFE + the plan margin + the
                 longer braking distance, puts a drone low over a pad while another is low within
                 the pad spacing (D51), leaves the drone with no radio neighbour, or takes it nearer
                 the geofence. (Numpy arrays: Review 13 evaluates many candidates at once.)
  6. CHOOSE      every feasible PACE (they are per drone); the HOLDs as the cheapest set that keeps
                 every pair at R_SAFE + the plan margin over the next hold_look_s (greedy: the
                 single hold that removes most conflict per second of waiting, again until none helps).
  7. COMMANDS    PACE on / off and HOLD (until a time) messages, numbered (a drone that misses one
                 keeps its last; a HOLD simply runs out).

A PACE starts at lag >= lag_on_s and ends at lag < lag_off_s, or when the drone leaves transit.
Never the working line or relays at their places (only the TRANSIT_STATES below).
"""

import math
import time

import numpy as np

# States in which a drone is in transit (D67: only these may be sped up). Not: riding_out /
# waiting_45 / descending_in / in_place (a spare locked to its worker on the line), sweeping /
# on_station (at work), waiting_home (waiting for the end).
TRANSIT_STATES = ("taking_off", "outbound", "job_out", "relieved", "leaving", "riding_home",
                  "home_corridor", "to_pad", "pad_approach", "landing", "descending")
# States in which a spare follows its job's planned track (predicted along it, never sped up)
TRACK_STATES = TRANSIT_STATES + ("riding_out", "waiting_45", "descending_in", "in_place")
# D69 step 1: a spare with its JOB still on its pad (it can be held before its take-off) ...
HOLD_SPARE_STATES = ("ready",)
# ... and a drone coming home whose descent has not begun (held over its pad, before the descent)
HOLD_LANDER_STATES = ("riding_home", "home_corridor", "to_pad", "pad_approach")


class LiveCfg:
    """swaps.live in mission.yaml."""

    def __init__(self, cfg, params):
        lv = (cfg.get("swaps") or {}).get("live") or {}
        sw = cfg.get("swaps") or {}
        self.enabled = bool(lv.get("enabled", False))
        self.cycle_s = float(lv.get("cycle_s", 1.0))
        self.lag_on_s = float(lv.get("lag_on_s", 5.0))
        self.lag_off_s = float(lv.get("lag_off_s", 1.0))
        self.horizon_s = float(lv.get("horizon_s", 150.0))
        self.dt = float(lv.get("dt_s", 0.5))
        self.match_m = float(lv.get("match_m", 8.0))           # a track point this near counts as "here"
        self.match_far_m = float(lv.get("match_far_m", 30.0))   # beyond this: off its track (no lag known)
        self.h_mps = min(10.0, float(lv.get("h_mps", 10.0)))     # D48 g
        self.up_mps = float(lv.get("up_mps", 7.0))
        self.dn_mps = float(lv.get("dn_mps", 7.0))
        self.queue_mps = float(lv.get("queue_mps", 7.0))
        self.v_3d = 10.0
        # nominal speeds of the plan (what the reference tracks were built with)
        self.h_nom = float(cfg["speed_mps"])
        # extra braking distance at the faster pace (measured, T9_speed_test): vertical stop from
        # 7 m/s commanded (8.5 real) 7.0 m against ~3.5 m from 5 m/s; horizontal 10 vs 9.5 m/s
        self.extra_brake_v_m = float(lv.get("extra_brake_v_m", 3.5))
        self.extra_brake_h_m = float(lv.get("extra_brake_h_m", 2.0))
        self.r_safe = float(params["R_SAFE"])
        self.margin = float(sw.get("sep_margin_m", 4.0))
        self.hop = float(cfg["planner"]["hop_margin"]) * float(params["R_COMM"])
        self.air = float(cfg["fleet"]["airborne_above_m"])
        self.pad_sep = float(lv.get("pad_sep_m", 24.0))
        self.low_m = self.r_safe + 1.0                           # "low over a pad" (Review 1 item 1)
        self.worse_m = float(lv.get("worse_m", 0.25))            # tolerance of "made worse"
        self.repeat_s = float(lv.get("repeat_s", 20.0))          # a PACE is repeated this long
        self.lag_log_s = float(lv.get("lag_log_s", 5.0))         # every transit drone's lag logged this often
        # D69 step 1 (T9 Review 13): HOLD candidates
        self.holds = bool(lv.get("holds", False))
        self.hold_look_s = float(lv.get("hold_look_s", 90.0))    # conflicts looked for this far ahead
        self.hold_steps = [float(x) for x in lv.get("hold_steps_s", [5, 10, 15, 20, 30, 45, 60, 90])]
        self.hold_max_s = float(lv.get("hold_max_s", 120.0))     # one drone, one gate: never held longer in all
        self.hold_w_spare = float(lv.get("hold_w_spare", 1.0))   # cost of a second of waiting: on the ground
        self.hold_w_lander = float(lv.get("hold_w_lander", 1.5)) # ... in the air (battery)
        self.hold_change_s = float(lv.get("hold_change_s", 3.0)) # a new HOLD only if its end moves this much
        self.hold_extra_m = float(lv.get("hold_extra_m", 0.0))   # conflict = closer than R_SAFE + margin + this
        # T9-179: a HOLD's conflict also counts the braking distance at the pair's predicted closing
        # speed, as the drones' own safety hold does (R_SAFE + 3 + v^2 / 2a + v x reaction)
        self.hold_brake = bool(lv.get("hold_brake", False))
        self.brake_a = float(cfg.get("accel_mps2", 2.5))
        self.react_s = float(sw.get("hold_reaction_s", 1.0))
        # T9-184: the drones' T9-181 rule in the HOLD conflict - no braking term for a pair where one
        # moves straight up or down and the other is still, if the pair never comes closer later on
        # than the limit plus the mover's braking overshoot (off: every closing pair brakes, T9-179)
        self.hold_leg_end = bool(lv.get("hold_leg_end", False))
        # ... judged as the drones judge it: their hold's base (the REAL R_SAFE + swaps.hold_margin_m)
        self.drone_hold_base = float(params["R_SAFE"]) + float(sw.get("hold_margin_m", 3.0))


class Reference:
    """The designed plan's flights (D67 item 1: "where the plan wants it now"), rebuilt once.
    tracks[(num, "spare"|"tired")] = (i0, xyz (n, 3)) on the grid (t = t0 + i * dt), planned times.
    lines[(kind, pos)] = (n, 3) the working place of a lane / relay key on the grid (no skips)."""

    def __init__(self, data, cfg, params, manifest):
        from mission.swap_plan import saved_planner
        t = time.time()
        sp, jobs = saved_planner(data, cfg, params, manifest)
        self.checks = sp.verify(jobs)
        g = sp.grid
        self.t0g, self.dtg, self.n = g.t0, g.dt, g.n
        order = sorted(jobs, key=lambda j: j.handover_t)          # (verify() builds them in this order)
        self.tracks = {}
        for k, j in enumerate(order):
            tr, ttr = sp.last_tracks[2 * k], sp.last_tracks[2 * k + 1]
            assert tr.name == j.spare and ttr.name == j.tired, "reference: track order"
            self.tracks[(j.num, "spare")] = (tr.i0, tr.xyz)
            self.tracks[(j.num, "tired")] = (ttr.i0, ttr.xyz)
        W = sp.workers(0, g.n, sp.last_windows, [])
        lanes = sorted(sp.plan.lane_x)
        keys = sorted(sp.roster["relay"])
        self.lines = {("surveyor", ln): W[:, j, :] for j, ln in enumerate(lanes)}
        self.lines.update({("relay", k): W[:, len(lanes) + j, :] for j, k in enumerate(keys)})
        self.pads = sorted({tuple(j.pad_from) for j in jobs} | {tuple(j.land_pad) for j in jobs})
        self.gcs = tuple((list(sp.plan.gcs_xyz) + [0.0])[:3])
        self.sp, self.jobs = sp, jobs                              # (kept: D69's agreement test with verify())
        self.build_s = round(time.time() - t, 2)

    def i_of(self, t):
        return (t - self.t0g) / self.dtg

    def line_at(self, kind, pos, ts):
        """Positions (len(ts), 3) of the working place at planned times ts (NaN outside)."""
        a = self.lines.get((kind, pos))
        if a is None:
            return np.full((len(ts), 3), np.nan)
        idx = np.clip(np.round(self.i_of(np.asarray(ts))).astype(int), 0, self.n - 1)
        return a[idx]


def track_point(i0, xyz, s, ref):
    """Planned position at planned time s on a track (clamped to its ends), linear between samples."""
    f = ref.i_of(s) - i0
    if f <= 0:
        return xyz[0]
    if f >= len(xyz) - 1:
        return xyz[-1]
    k = int(f)
    w = f - k
    return xyz[k] * (1.0 - w) + xyz[k + 1] * w


def airborne_dists(P, O, air):
    """(K, M) distances from one drone's positions P (K, 3) to M others O (K, M, 3), inf where either is
    not airborne (z <= air) or absent (NaN). THE separation rule of the live planner, the same as
    verify()'s (swap_plan.full_check / _min_dist): every airborne pair, every sample, 3D distance."""
    d = np.linalg.norm(O - P[:, None, :], axis=2)
    ok = (O[:, :, 2] > air) & (P[:, 2] > air)[:, None] & ~np.isnan(d)
    return np.where(ok, d, np.inf)


def pair_min(A, air):
    """Closest airborne pair over a whole picture A (T, N, 3): (distance, i, j, sample), by
    airborne_dists - for the test that the live planner's check and verify() agree."""
    best = (math.inf, None, None, None)
    for i in range(A.shape[1] - 1):
        d = airborne_dists(A[:, i, :], A[:, i + 1:, :], air)
        if d.size and np.isfinite(d).any():
            k = int(np.argmin(d))
            t, j = divmod(k, d.shape[1])
            if d[t, j] < best[0]:
                best = (float(d[t, j]), i, i + 1 + j, t)
    return best


class Member:
    """One drone in the prediction: how it moves over the horizon."""

    def __init__(self, name, kind, **kw):
        self.name, self.kind = name, kind          # kind: "track" | "line" | "drift"
        self.__dict__.update(kw)


class LivePlanner:

    def __init__(self, ref, cfg, params, log, node="GCS"):
        self.ref, self.lc, self.log, self.node = ref, LiveCfg(cfg, params), log, node
        self.paced = {}            # drone -> {"seq", "on", "num", "role", "since"}
        self.held = {}             # drone -> {"seq", "until", "at", "since", "first", "num"} (D69 HOLD)
        self._piece_cache = {}     # id(track) -> (track, still pieces, PACE factors) (warp, cached)
        self._dtop = {}            # (num) -> planned time of the top of the tired drone's last descent
        self.seq = 0
        self.s_last = {}           # (drone, num, role) -> last matched planned time (monotone hint)
        self.lag = {}              # drone -> (lag s, num, role, state) at the last cycle
        self.last_cycle = None
        self.stats = {"cycles": 0, "pace_on": 0, "pace_off": 0, "refused": 0, "refused_why": {},
                      "cycle_ms_max": 0.0, "cycle_ms_sum": 0.0, "holds": 0, "hold_s": 0.0}

    # ----- 1. state + 3. lag ---------------------------------------------------------------------
    def roles(self, jobs, st):
        """drone -> (job, "spare" | "tired") for every drone following a job's track now."""
        out = {}
        for j in jobs:
            s = j.get("status")
            if s in ("sent", "in_place") and st(j["spare"]) in TRACK_STATES:
                out[j["spare"]] = (j, "spare")
            if s in ("handed", "done") and j.get("handover"):
                frm = j["handover"]["frm"]
                if st(frm) in TRANSIT_STATES:
                    out[frm] = (j, "tired")
        return out

    def match(self, name, j, role, p, tau):
        """(planned time s* of the drone's position on its track, distance m) or (None, d)."""
        tr = self.ref.tracks.get((j["num"], role))
        if tr is None:
            return None, math.inf
        i0, xyz = tr
        ts = self.ref.t0g + (i0 + np.arange(len(xyz))) * self.ref.dtg
        lo = self.s_last.get((name, j["num"], role), -math.inf) - 5.0
        ok = (ts >= lo) & (ts <= tau + 120.0)
        if not ok.any():
            return None, math.inf
        d = np.linalg.norm(xyz - np.asarray(p, float), axis=1)
        d = np.where(ok, d, np.inf)
        k = int(np.argmin(d))
        if d[k] > self.lc.match_far_m:
            return None, float(d[k])
        if d[k] <= self.lc.match_m:
            # of the points (almost) as near as the nearest, the one nearest the plan's now: a planned
            # WAIT (many points at one place) counts as on time while the plan still waits there
            near = d <= d[k] + 1.0
            k = int(np.argmin(np.where(near, np.abs(ts - tau), np.inf)))
        self.s_last[(name, j["num"], role)] = float(ts[k])
        return float(ts[k]), float(d[k])

    # ----- 5. prediction ---------------------------------------------------------------------------
    def warp(self, i0, xyz, s, tau0, K, pace, hold_at=None, hold_s=0.0):
        """Positions (K, 3) of a drone on its track from planned time s, with the plan's now at
        tau0: it moves along the track at the plan's pace (x the PACE factor of each piece when
        `pace`), and passes a planned WAIT at once while it is behind the plan (the plan waits
        there for something that comes at its own time: a ride, a gate). D69 HOLD: on reaching
        planned time hold_at it stays where it is for hold_s seconds, then goes on."""
        lc, ref = self.lc, self.ref
        n = len(xyz)
        if n < 2:
            return np.repeat(np.asarray(xyz[:1], float), K, axis=0)
        t_end = ref.t0g + (i0 + n - 1) * ref.dtg
        held = 0.0 if hold_at is not None else math.inf
        still, rates = self._pieces(xyz)
        S = np.empty(K)                                        # (the planned time reached at each step)
        for k in range(K):
            S[k] = s
            tau = tau0 + k * lc.dt
            rem = lc.dt
            while rem > 1e-9 and s < t_end:
                if held < hold_s and s >= hold_at - 1e-9:
                    step = min(rem, hold_s - held)
                    held += step
                    rem -= step
                    continue
                f = ref.i_of(s) - i0
                a = min(n - 2, max(0, int(math.floor(f + 1e-9))))
                t_next = ref.t0g + (i0 + a + 1) * ref.dtg
                if still[a]:                                   # a planned wait
                    if s < tau:
                        s = min(t_next, tau)                   # behind: no need to wait
                        continue
                    step = min(rem, t_next - s)
                    s += step
                    rem -= step
                    continue
                rate = rates[a] if pace else 1.0
                step_s = min(rem * rate, t_next - s)           # planned seconds covered
                s += step_s
                rem -= step_s / rate
        # positions at those planned times, all at once (track_point's rule: clamped, linear)
        f = np.clip((S - ref.t0g) / ref.dtg - i0, 0.0, n - 1)
        a = np.minimum(f.astype(int), n - 2)
        w = (f - a)[:, None]
        return xyz[a] * (1.0 - w) + xyz[a + 1] * w

    def _pieces(self, xyz):
        """Per piece of a track: is it a planned wait, and its PACE factor (cached per track)."""
        c = self._piece_cache.get(id(xyz))
        if c is None or c[0] is not xyz:
            seg = np.diff(np.asarray(xyz, float), axis=0) / self.ref.dtg
            h = np.hypot(seg[:, 0], seg[:, 1])
            v = seg[:, 2]
            still = (h < 0.3) & (np.abs(v) < 0.3)
            rates = [self.pace_factor(hh, vv) for hh, vv in zip(h.tolist(), v.tolist())]
            c = self._piece_cache[id(xyz)] = (xyz, still.tolist(), rates)
        return c[1], c[2]

    def pace_factor(self, h, v):
        """How much faster a piece of track (planned h, v m/s) goes at the PACE speeds."""
        lc = self.lc
        f = []
        if h > 0.3:
            f.append(lc.h_mps / max(h, lc.h_nom * 0.5))
        if v > 0.3:
            f.append(lc.up_mps / v)
        elif v < -0.3:
            f.append(lc.dn_mps / -v)
        sp3 = math.hypot(h, v)
        if sp3 > 0.3:
            f.append(lc.v_3d / sp3)
        return max(1.0, min(f)) if f else 1.0

    def predict(self, members, now, sh, K):
        """{name: (K, 3)} for every member over the horizon."""
        ref, lc = self.ref, self.lc
        out = {}
        for m in members:
            if m.kind == "line":
                ts = (now - sh) + np.arange(K) * lc.dt
                out[m.name] = ref.line_at(m.place[0], m.place[1], ts)
            elif m.kind == "track":
                out[m.name] = self.warp(m.i0, m.xyz, m.s, m.tau0, K, m.pace,
                                        getattr(m, "hold_at", None), getattr(m, "hold_s", 0.0))
            else:                                              # drift 5 s, then stop
                tt = np.minimum(np.arange(K) * lc.dt, 5.0)[:, None]
                out[m.name] = np.asarray(m.p)[None, :] + tt * np.asarray(m.v)[None, :]
        return out

    # ----- 5. evaluate (the check, consistent with verify()'s rules) ---------------------------------
    def evaluate(self, name, P_new, P_old, others, pad):
        """Refusal reasons (empty = feasible) for drone `name` flying P_new instead of P_old,
        against the others' predicted positions {n: (K, 3)}. Each rule refuses only what the change
        makes WORSE than not changing (the run-time holds stay the last guard for the rest)."""
        lc = self.lc
        why = []
        names = [n for n in others if n != name]
        if names:
            O = np.stack([others[n] for n in names], axis=1)              # (K, M, 3)
            air_o = (O[:, :, 2] > lc.air) & ~np.isnan(O[:, :, 2])
            def dists(P):
                return airborne_dists(P, O, lc.air)
            dn, do = dists(P_new), dists(P_old)
            need = lc.r_safe + lc.margin + max(lc.extra_brake_v_m, lc.extra_brake_h_m)
            mn, mo = dn.min(axis=0), do.min(axis=0)
            bad = (mn < need) & (mn < mo - lc.worse_m)
            if bad.any():
                m = int(np.argmin(np.where(bad, mn, np.inf)))
                why.append(f"separation {mn[m]:.1f} m from {names[m]} (unchanged {mo[m]:.1f} m)")
            # radio: a neighbour (or the GCS) within the hop limit at every step
            G = np.asarray(self.ref.gcs, float)
            def cut(P):
                d = np.linalg.norm(O - P[:, None, :], axis=2)
                link = (np.where(air_o, d, np.inf) <= lc.hop).any(axis=1)
                link |= np.linalg.norm(P - G[None, :], axis=1) <= lc.hop
                return int(((~link) & (P[:, 2] > lc.air)).sum())
            cn, co = cut(P_new), cut(P_old)
            if cn > co:
                why.append(f"radio: {cn - co} more steps with no neighbour in reach")
            # pads (D51): low over our pad while another drone is low within pad_sep of it
            if pad is not None:
                pd = np.asarray(pad, float)
                def pad_clash(P):
                    low = (P[:, 2] < lc.low_m) & (P[:, 2] > lc.air) & \
                        (np.hypot(P[:, 0] - pd[0], P[:, 1] - pd[1]) < 5.0)
                    o_low = (O[:, :, 2] < lc.low_m) & air_o & \
                        (np.hypot(O[:, :, 0] - pd[0], O[:, :, 1] - pd[1]) < lc.pad_sep)
                    return int((low[:, None] & o_low).any(axis=1).sum())
                pn, po = pad_clash(P_new), pad_clash(P_old)
                if pn > po:
                    why.append(f"pads: {pn - po} more steps low over the pad next to another")
        # geofence: the same path, faster - never nearer the fence (checked anyway, cheap)
        fence = getattr(self, "fence", None)
        if fence is not None:
            vn = sum(1 for p in P_new if fence.violation(*p))
            vo = sum(1 for p in P_old if fence.violation(*p))
            if vn > vo:
                why.append("geofence")
        return why

    # ----- the cycle -------------------------------------------------------------------------------
    def cycle(self, now, sh, jobs, table, st, lost, holders):
        """One cycle. jobs: the GCS's job list; table: its neighbour table; st(n): state;
        holders: {(kind, pos): name} who works at each place now. Returns [(name, payload)] PACE
        commands to send (each repeated by the caller until the next change)."""
        lc = self.lc
        if self.last_cycle is not None and now - self.last_cycle < lc.cycle_s - 1e-6:
            return self.commands()
        self.last_cycle = now
        t_wall = time.time()
        K = int(round(lc.horizon_s / lc.dt)) + 1
        roles = self.roles(jobs, st)
        members, info = [], {}
        seen = set()
        for n, (j, role) in roles.items():
            if n in lost:
                continue
            e = table.estimate(n, now)
            if e is None:
                continue
            tau = now - sh - j.get("retime", 0.0)
            s, d = self.match(n, j, role, e[:3], tau)
            if s is None:
                members.append(Member(n, "drift", p=e[:3], v=e[3:6]))
                seen.add(n)
                continue
            i0, xyz = self.ref.tracks[(j["num"], role)]
            lag = tau - s
            pad = tuple(j["land_pad"]) if role == "tired" else tuple(j["pad_from"])
            info[n] = dict(j=j, role=role, lag=lag, s=s, tau=tau, i0=i0, xyz=xyz, pad=pad, state=st(n))
            on = bool(self.paced.get(n, {}).get("on"))
            mem = Member(n, "track", i0=i0, xyz=xyz, s=s, tau0=tau, pace=on)
            if lc.holds and role == "tired" and info[n]["state"] in HOLD_LANDER_STATES:
                s_d = self.descent_top(j["num"], i0, xyz, pad)
                if s_d is not None and s < s_d - 1.0:            # (its descent has not begun: it can wait)
                    info[n]["gate"] = ("descent", s_d)
                    mem.hold_at, mem.hold_s = s_d, self.hold_left(n, "descent", now)
            members.append(mem)
            seen.add(n)
            self.lag[n] = (round(lag, 1), j["num"], role, st(n))
        ground = {}
        if lc.holds:
            # D69: spares with their JOB still on their pads - they take off as their track says (at
            # once if behind it), after any HOLD; the prediction sees their climb before it begins
            for j in jobs:
                n = j["spare"]
                if j.get("status") != "sent" or n in seen or n in lost or st(n) not in HOLD_SPARE_STATES:
                    continue
                tr = self.ref.tracks.get((j["num"], "spare"))
                if tr is None:
                    continue
                i0, xyz = tr
                tau = now - sh - j.get("retime", 0.0)
                s0 = self.ref.t0g + i0 * self.ref.dtg
                ground[n] = dict(j=j, role="spare", i0=i0, xyz=xyz, s=s0, tau=tau, pad=tuple(j["pad_from"]),
                                 state=st(n), gate=("takeoff", s0), wait0=max(0.0, s0 - tau))
                members.append(Member(n, "track", i0=i0, xyz=xyz, s=s0, tau0=tau, pace=False, hold_at=s0,
                                      hold_s=max(ground[n]["wait0"], self.hold_left(n, "takeoff", now))))
                seen.add(n)
        for (kind, pos), n in holders.items():
            if n and n not in seen and n not in lost and isinstance(pos, int) and \
                    st(n) not in TRANSIT_STATES + (None, "ground", "ready", "landed", "swapping"):
                members.append(Member(n, "line", place=(kind, pos)))
                seen.add(n)
        for n in table.names():
            if n in seen or n in lost or n == self.node:
                continue
            e = table.estimate(n, now)
            if e is not None and e[2] > lc.air and not e[7]:
                members.append(Member(n, "drift", p=e[:3], v=e[3:6]))
        P = self.predict(members, now, sh, K)
        # candidates (Review 12: PACE on / keep / off, per drone in transit)
        for n, it in info.items():
            cur = self.paced.get(n, {})
            on = bool(cur.get("on"))
            transit = it["state"] in TRANSIT_STATES
            want = transit and (it["lag"] >= lc.lag_on_s or (on and it["lag"] >= lc.lag_off_s))
            if want and not on:
                P_new = self.warp(it["i0"], it["xyz"], it["s"], it["tau"], K, True)
                why = self.evaluate(n, P_new, P[n], P, it["pad"])
                if why:
                    self.stats["refused"] += 1
                    w = why[0].split(" ")[0]
                    self.stats["refused_why"][w] = self.stats["refused_why"].get(w, 0) + 1
                    if cur.get("refused_logged") is None or now - cur["refused_logged"] > 30.0:
                        self.paced[n] = dict(cur, refused_logged=now)
                        self.log.event(now, "live_refused", node=self.node, drone=n, num=it["j"]["num"],
                                       role=it["role"], lag_s=round(it["lag"], 1), why=why[:3])
                    continue
                self.set_pace(n, True, now, it)
                P[n] = P_new                                    # (the next drone sees this one faster)
            elif on and not want:
                self.set_pace(n, False, now, it)
        for n in list(self.paced):
            if self.paced[n].get("on") and n not in info:     # left its track / transit: off
                self.set_pace(n, False, now, None)
        if lc.holds:
            gates = {n: it for n, it in info.items() if it.get("gate")}
            gates.update(ground)
            self.plan_holds(now, P, gates, K)
        ms = (time.time() - t_wall) * 1000.0
        self.stats["cycles"] += 1
        self.stats["cycle_ms_sum"] += ms
        self.stats["cycle_ms_max"] = max(self.stats["cycle_ms_max"], ms)
        if now - getattr(self, "_lag_logged", -1e9) >= lc.lag_log_s:
            self._lag_logged = now
            self.log.event(now, "live_lag", node=self.node, ms=round(ms, 1),
                           lags={n: [round(it["lag"], 1), it["j"]["num"], it["role"], it["state"],
                                     bool(self.paced.get(n, {}).get("on"))] for n, it in info.items()})
        return self.commands()

    # ----- D69 step 1: HOLD candidates ------------------------------------------------------------
    def descent_top(self, num, i0, xyz, pad):
        """Planned time of the top of the tired drone's last descent onto its pad (None if its
        track does not end with one), cached per job."""
        if num in self._dtop:
            return self._dtop[num]
        k = len(xyz) - 1
        pd = np.asarray(pad[:2], float)
        while k > 0 and abs(xyz[k - 1, 2] - xyz[k, 2]) <= 0.05 and np.hypot(*(xyz[k - 1, :2] - pd)) < 3.0:
            k -= 1                                                # (on the pad after landing)
        k_end = k
        while k > 0 and xyz[k - 1, 2] > xyz[k, 2] + 0.05 and np.hypot(*(xyz[k - 1, :2] - pd)) < 3.0:
            k -= 1
        out = None if k == k_end else self.ref.t0g + (i0 + k) * self.ref.dtg
        self._dtop[num] = out
        return out

    def hold_left(self, n, at, now):
        h = self.held.get(n)
        if h is None or h["at"] != at:
            return 0.0
        return max(0.0, h["until"] - now)

    @staticmethod
    def _leg_end_waive(Pn, O, d, brk, base, dt, still=0.5, vert=0.3):
        """T9-184 (the drones' T9-181 rule): (K, M) True where the pair's braking term is waived -
        one of the two moves straight up or down (horizontal speed < vert), the other is still
        (speed < still), and the pair is never closer later on (the rest of the look) than base (the
        drones' hold base, R_SAFE + hold_margin_m: where their own T9-181 rule lets them go) plus the
        braking overshoot brk. The plain conflict (closer than R_SAFE + margin) stays."""
        def speeds(X):
            with np.errstate(invalid="ignore"):
                V = np.diff(X, axis=0) / dt
            V = np.concatenate([V, V[-1:]], axis=0) if len(V) else np.zeros_like(X)
            return np.nan_to_num(np.linalg.norm(V, axis=-1), nan=0.0), np.nan_to_num(np.linalg.norm(V[..., :2], axis=-1), nan=0.0)
        sn, hn = speeds(Pn)                                   # (K,)
        so, ho = speeds(O)                                    # (K, M)
        one = ((hn < vert)[:, None] & (so < still)) | ((sn < still)[:, None] & (ho < vert))
        fut = np.minimum.accumulate(d[::-1], axis=0)[::-1]   # the pair's closest from each sample on
        return one & (fut - brk >= base)

    def plan_holds(self, now, P, gates, K):
        """Choose the HOLDs (greedy): every drone at a gate gets candidates hold = 0, 5, ... s (from
        now); each is predicted (P with that drone's hold) and scored by how deep it leaves the
        drone's conflicts - any other airborne member closer than R_SAFE + the plan margin within
        hold_look_s - plus its cost (seconds x weight: on the ground less than in the air). The
        best change against the holds in force is taken, P updated, and again until no change
        helps. A hold in force that is no longer needed is ended (hold 0 wins when it is as good)."""
        lc = self.lc
        if not gates:
            self._expire_holds(now)
            return
        Kl = min(K, int(round(lc.hold_look_s / lc.dt)) + 1)
        need = lc.r_safe + lc.margin + lc.hold_extra_m

        def pen(n, Pn):
            names = [m for m in P if m != n]
            if not names:
                return 0.0, None
            O = np.stack([P[m][:Kl] for m in names], axis=1)
            d = airborne_dists(Pn[:Kl], O, lc.air)
            lim = need
            if lc.hold_brake and len(d) > 1:
                # T9-179: closing speed between samples (inf - inf = nan -> 0)
                with np.errstate(invalid="ignore"):
                    v = np.nan_to_num((d[:-1] - d[1:]) / lc.dt, nan=0.0, posinf=0.0, neginf=0.0)
                v = np.clip(np.vstack([v, v[-1:]]), 0.0, None)
                brk = v * v / (2.0 * lc.brake_a)
                lim = need + brk + v * lc.react_s
                if lc.hold_leg_end:
                    lim = np.where(self._leg_end_waive(Pn[:Kl], O, d, brk, lc.drone_hold_base, lc.dt), need, lim)
            short = np.clip(lim - d, 0.0, None)
            p = float(short.max(axis=0).sum())                   # depth of every pair's worst moment
            m = int(np.argmax(short.max(axis=0)))
            return p, (names[m] if p > 0 else None)

        cur, why0 = {}, {}                                       # drone -> (hold s from now, pen)
        for n, it in gates.items():
            h = self.hold_left(n, it["gate"][0], now)
            p0, why0[n] = pen(n, P[n])                           # (whom it would meet without a change)
            cur[n] = (h, p0)
        chosen, h_init = {}, {n: c[0] for n, c in cur.items()}
        for _round in range(4):
            best = None
            for n, it in gates.items():
                at, s_g = it["gate"]
                w = lc.hold_w_spare if at == "takeoff" else lc.hold_w_lander
                h0, p0 = cur[n]
                if p0 <= 0.0 and h0 <= 0.0:
                    continue
                first = self.held.get(n, {}).get("first", now) if self.held.get(n, {}).get("at") == at else now
                wait0 = it.get("wait0", 0.0)
                for hs in [0.0] + lc.hold_steps:
                    if hs == h0 or now - first + hs > lc.hold_max_s:
                        continue
                    Pn = self.warp(it["i0"], it["xyz"], it["s"], it["tau"], K, False, s_g, max(wait0, hs))
                    p, o = pen(n, Pn)
                    gain = (p0 - p) * 1000.0 - (hs - h0) * w     # less conflict, at the least waiting
                    if p > p0 + 1e-6:
                        continue
                    if best is None or gain > best[0] + 1e-9:
                        best = (gain, n, hs, p, o, Pn)
            if best is None or best[0] <= 1e-9:
                break
            gain, n, hs, p, o, Pn = best
            P[n] = Pn
            cur[n] = (hs, p)
            for m in gates:                                      # (others' conflicts change with it)
                if m != n:
                    cur[m] = (cur[m][0], pen(m, P[m])[0])
            chosen[n] = (hs, why0.get(n) or o, p)
        for n, (hs, o, p) in chosen.items():
            # T9-179: one HOLD per drone per cycle, the greedy's last word (b026 replay: 5 s then 0 s
            # to the same drone within one cycle, both sent)
            if abs(hs - h_init[n]) > 1e-9:                       # (back where it started: no message)
                self.set_hold(n, hs, gates[n], now, o, p)
        self._expire_holds(now)

    def set_hold(self, n, hs, it, now, against, pen_left):
        at = it["gate"][0]
        old = self.held.get(n)
        until = now + hs
        if old is not None and old["at"] == at and abs(old["until"] - until) < self.lc.hold_change_s and hs > 0:
            return
        self.seq += 1
        first = old["first"] if old is not None and old["at"] == at and old["until"] > now else now
        self.held[n] = {"seq": self.seq, "until": until, "at": at, "since": now, "first": first,
                        "num": it["j"]["num"]}
        if hs > 0:
            self.stats["holds"] += 1
            self.stats["hold_s"] += hs
        self.log.event(now, "live_hold", node=self.node, drone=n, at=at, hold_s=round(hs, 1), seq=self.seq,
                       num=it["j"]["num"], role=it["role"], against=against, left_m=round(pen_left, 1),
                       state=it["state"])

    def _expire_holds(self, now):
        for n in list(self.held):
            h = self.held[n]
            if h["until"] < now - self.lc.repeat_s and now - h["since"] > self.lc.repeat_s:
                del self.held[n]

    def set_pace(self, n, on, now, it):
        self.seq += 1
        self.paced[n] = {"seq": self.seq, "on": on, "since": now,
                         "num": it["j"]["num"] if it else None, "role": it["role"] if it else None}
        self.stats["pace_on" if on else "pace_off"] += 1
        self.log.event(now, "live_pace", node=self.node, drone=n, on=on, seq=self.seq,
                       num=it["j"]["num"] if it else None, role=it["role"] if it else None,
                       lag_s=round(it["lag"], 1) if it else None, state=it["state"] if it else None)

    def stop_all(self, now):
        """The mission end: every PACE off and every HOLD ended (once), then repeated as usual."""
        for n in list(self.paced):
            if self.paced[n].get("on"):
                self.set_pace(n, False, now, None)
        for n, h in list(self.held.items()):
            if h["until"] > now:
                self.seq += 1
                self.held[n] = dict(h, seq=self.seq, until=now, since=now)
                self.log.event(now, "live_hold", node=self.node, drone=n, at=h["at"], hold_s=0.0, seq=self.seq,
                               num=h["num"], role=None, against=None, left_m=None, state="end")
        self.last_cycle = now
        return self.commands()

    def payload(self, n):
        p = self.paced[n]
        lc = self.lc
        return {"cmd": "PACE", "to": n, "seq": p["seq"], "on": p["on"], "h": lc.h_mps, "up": lc.up_mps,
                "dn": lc.dn_mps, "queue": lc.queue_mps}

    def hold_payload(self, n):
        h = self.held[n]
        return {"cmd": "HOLD", "to": n, "seq": h["seq"], "until": round(h["until"], 2), "at": h["at"]}

    def commands(self):
        """Every drone's newest PACE and HOLD, repeated for repeat_s after it changed (the radio
        may lose one; a drone keeps the last it heard)."""
        now = self.last_cycle or 0.0
        out = [(n, self.payload(n)) for n, p in self.paced.items()
               if "seq" in p and now - p["since"] <= self.lc.repeat_s]
        out += [(n, self.hold_payload(n)) for n, h in self.held.items() if now - h["since"] <= self.lc.repeat_s]
        return out
