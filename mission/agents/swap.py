"""
swap.py - the drone agent of task T9 (D53): in-flight battery swaps. ONE class for every drone
(formation and spares): a spare may relieve a surveyor or a relay (the planner's single spare
pool, decision T9-10), so a drone's role changes during the mission.

It reuses the T7r2 agents (mission/agents/sortie.py): take-off, the formation's launch and START,
the sweep, the D50 relay placement and joining, the trickle recall at the mission end, the pad
gate (D51) and the battery swap. New here:

  JOB (GCS -> spare)    take off; out at 45 m along the corridor track, then the scaled line
                        (mission/swaps.py Rider) to beside the worker (surveyor job) or along
                        the chain path to above the insertion place (relay job, key + 0.5);
                        come down to 20 m; report "in_place".
  HANDOVER (GCS -> both) the spare takes the duty (surveyor: slides onto the lane); the tired
                        drone gives it up: it climbs to 70 m (a surveyor still on its lane's
                        schedule, camera on up to safe_z; a relay on its place, still counted by
                        the others until relay_leave_z_m), rides home on the scaled line at 70 m,
                        flies the corridor to its gate, lands on the pad the GCS booked, swaps
                        its battery and is a spare again.
  ROSTER                who holds which lane and relay key: versioned, from the GCS's heartbeat,
                        passed on in every drone's heartbeat (like the T7r2 LOST list).

Honest autonomy (CLAUDE.md 12): what a drone knows of the others comes from heartbeats and
commands only; the schedule's times come in the JOB command.
"""

import math
import time

from mission.agents.flight import MissionDrone
from mission.agents.sortie import AIRBORNE_STATES, CHAIN_STATES, SortieRelay, SortieSurveyor
from mission.chain import length, point_at, relay_arcs
from mission.mission_plan import _project, home_route, start_stop_distance, start_stop_time
from mission.pads import can_pair, gate_y, track_y
from mission.radio import GCS
from mission.swap_plan import leg_xy
from mission.swaps import side_offset_vec
from mission.sweep import LineSchedule, PassResync
from mission.swaps import Line, Rider, SwapCfg, climb_top_speed

# States of a drone on its way out to a job (airborne, not working yet)
OUT_STATES = ("job_takeoff", "job_out", "riding_out", "waiting_45", "descending_in", "in_place")
# States of a relieved drone on its way home (airborne)
HOME_STATES = ("relieved", "leaving", "riding_home", "home_corridor", "at_gate", "to_pad", "pad_approach", "landing")
SWAP_AIRBORNE = tuple(dict.fromkeys(AIRBORNE_STATES + OUT_STATES + HOME_STATES))
# A relay holds its place (counted by the others) in these states; "leaving" = climbing out
SWAP_CHAIN_STATES = CHAIN_STATES + ("leaving", "in_place")


class _FrozenLine:
    """T9-125: a stand-in for swaps.Line after the RECALL (the line has stopped): its y never
    moves, so a rider's scaled-line y (c x line y) stays at the given y."""

    def __init__(self, y_scaled, c):
        self.y0 = float(y_scaled) / c if c else 0.0

    def yv(self, t):
        return self.y0, 0.0

    def y(self, t):
        return self.y0


class _RoleView:
    """The plan as this drone knows it now: the same plan, with the roles from the roster."""

    def __init__(self, plan, roles):
        self._plan, self.roles = plan, roles

    def __getattr__(self, name):
        return getattr(self._plan, name)


class _BlendGeo:
    """The plan's relay geometry for ONE drone, with decision T9-27: when the number of relays it
    counts (or its rank) changes, its place moves from the old arc position on the chain path to
    the new one over relay_respace_s (smoothstep), instead of being chased at once at place
    speed + respace_catchup_mps. Every relay blends at the same moment, so their order along the
    path is kept and no gap is ever smaller than the smaller of the old and new spacing (the
    planner's model, relay_xy). Dry run 8 (553 s, 19.91 m): after a 5 -> 4, the relays chased
    their new places independently while the chain contracted; one slowed at the corridor
    corner cap and the next ran into it at 9.3 m/s."""

    def __init__(self, base, drone):
        self._base, self._d = base, drone

    def __getattr__(self, name):
        return getattr(self._base, name)

    def point(self, end_xy, rank, n):
        b = self._d.relay_blend()
        if b is None or (rank, n) != b[0]:
            return self._base.point(end_xy, rank, n)
        (_rn, f0, w) = b
        p = self._base.path(end_xy)
        L, smin = length(p), self._base.s_min(p)
        s1 = relay_arcs(L, n, smin)[rank]
        s0 = f0 * L                       # (where we were along the path when this blend began)
        return point_at(p, s0 + w * (s1 - s0)) + (self._base.alt,)

    def frac(self, end_xy, rank, n):
        """Our place as a fraction of the path length (with any blend now in progress)."""
        p = self._base.path(end_xy)
        L = length(p)
        q = self.point(end_xy, rank, n)
        return _project(p, q[:2]) / max(1e-6, L)


class _GeoPlan:
    """The plan with this drone's own relay geometry (_BlendGeo); everything else shared."""

    def __init__(self, plan, geo):
        self._plan, self.relay_geo = plan, geo

    def __getattr__(self, name):
        return getattr(self._plan, name)


def _key(k):
    """A roster key from JSON: '2' -> 2, '2.5' -> 2.5."""
    f = float(k)
    return int(f) if f == int(f) else f


class SwapDrone(SortieSurveyor):
    """Every drone of the T9 mission."""

    def __init__(self, name, stack, plan, cfg, log, drone, params):
        MissionDrone.__init__(self, name, stack, plan, cfg, log, drone, params)
        # MissionSurveyor's parts (camera, reports, sweep) - for whoever flies a lane
        import threading
        self.x = plan.lane_x[self.index] if self.role == "surveyor" else plan.lane_x[0]
        self.route = LineSchedule(self.x, plan.y_turn, *plan.route_args)
        self.peaks, self.turn_lags = {}, []
        self.resync = PassResync(self.mcfg["catchup_mps"])
        self.detector = None
        self.pending = {}
        self.report_lock = threading.Lock()
        self.report_counts = {"confirmed": 0, "reports": 0, "skipped_already_reported": 0,
                              "skipped_already_pending": 0, "sends": 0}
        self.t7_init()
        # SortieRelay's parts - for whoever holds a relay place
        self.source_counts = {"schedule": 0, "plan": 0}
        self.respace, self._last_n = [], None
        self.near_route = LineSchedule(plan.x_near, plan.y_turn, *plan.route_args)
        self._recall_keys = None
        gf = cfg.get("geofence", {})
        self._relay_fence = (gf.get("relay_real_decel_mps2"), gf.get("relay_react_s"))
        self._gov_fence = (self.gov.fence_real_decel_mps2, self.gov.fence_react_s)
        # T9
        self.sc = SwapCfg(cfg, params)
        self._rn, self._blend = None, None              # decision T9-27 (relay_blend)
        self.plan = _GeoPlan(plan, _BlendGeo(plan.relay_geo, self))
        # Review 1 item 2 (b): our safety hold looks at the closest approach (MissionDrone.guard)
        self.cpa_horizon_s, self.cpa_margin_m = self.sc.hold_cpa_horizon_s, self.sc.hold_cpa_margin_m
        # decision T9-17: neighbours that say they hold count as stopped; a relay climbing out
        # brakes only for its own motion
        self.hold_aware, self.own_closing_states = True, ("leaving",)
        self.accel_ahead_s = self.sc.accel_ahead_s or None     # T9-56
        self.hold_leg_end = getattr(self.sc, "hold_leg_end", False)   # T9-181 (vertical moves: see safety.braking_conflict)
        self.accel_ahead_only = set(getattr(self.sc, "accel_ahead_only", None) or ())   # T9-178 (empty: all)
        # (relays re-space at respace_catchup_mps from the swaps section: dry run 5 tried 2.5 m/s
        # - worse: the inner relays then moved out of the way too slowly; kept at T7r2's 5.0)
        self.mcfg = dict(self.mcfg, respace_catchup_mps=self.sc.respace_catchup_mps,
                         yield_margin_m=self.sc.yield_margin_m,   # (T9-48)
                         hold_reaction_s=self.sc.hold_reaction_s,  # (T9-50)
                         hold_margin_m=self.sc.hold_margin_m,      # (T9-54)
                         yield_climb_descent=self.sc.yield_climb_descent,   # (T9-146)
                         yield_step_down_climb=self.sc.yield_step_down_climb,   # (T9-156)
                         yield_descent_climb_m=getattr(self.sc, "yield_descent_climb_m", None),   # (T9-182)
                         swap_s=self.sc.swap_s)                    # (D64 b: 90 s in this mode)
        self._climb_base = float(cfg["mission"]["climb_mps"])            # (D64 a: the two-sortie climb rate)
        self.lane_names = {i: plan.name_of("surveyor", i) for i in plan.lane_x}
        self.relay_names = {k: n for n, k in plan.relay_keys.items()}
        self.roster_v = 0
        self.job = None                   # the JOB we fly (from the GCS)
        self.handover = None              # the HANDOVER that ends our duty
        self.took_over = None             # the HANDOVER that gave us our duty
        self.slide = None                 # (t_start, offset m): sliding onto our lane
        self.lane_off = 0.0               # Review 1 item 3b: our lane minus our route's lane (after a close-up)
        self.line = None                  # swaps.Line from the START time
        self.home_rank = None
        self.relieved_count = 0
        self.end_cmd = {}                 # D63: {job num: "back" | "finish"} from the GCS's END
        self.end_formation = False        # D63 step 4: our GO HOME is the formation's (T7r2 rules only)
        self._end_hold = None             # D63: the point a finishing spare holds beside the stopped line
        self._apply_role_fence()
        self._roles_view()
        # T9-172 (plain bug, b023 s1: every climb-out flown at 2.5-3.0 m/s, the plan's 5): the speed
        # governor's vertical ceiling (governor.vertical_max_mps, 3.0) capped every climb we command
        # at swaps.climb_mps (D64 a: 5 m/s) - our climb-outs and take-off climbs went at 3 m/s
        self._gov_v0 = self.gov.v_max0
        self._set_gov_vertical()
        # D67 (T9 Review 12): the live planner's PACE - this drone's transit speeds while it is late
        self._pace_seq = 0
        self._pace_base = {k: getattr(self.sc, k) for k in ("climb", "land_descent", "land_descent_a", "queue_v",
                                                              "ride_v")}
        self.cruise_now = None
        self._hold_seq = 0                # D69: the newest HOLD heard
        self.gcs_hold = None              # D69: (until sim t, "takeoff" | "descent") from the GCS

    def _set_gov_vertical(self):
        with self.gov._lock:
            was_default = abs(self.gov.v_max - self.gov.v_max0) < 1e-9
            self.gov.v_max0 = max(self._gov_v0, self.sc.climb)
            if was_default:
                self.gov.v_max = self.gov.v_max0

    def set_pace(self, p):
        """D67: PACE on (p = the GCS's payload) - climbs at p["up"], descents over the pad at p["dn"]
        (the last land_from_m by the autopilot's LAND as before), horizontal legs, rides and queue
        moves at up to p["h"] / p["queue"] (all <= 10.0 m/s; the governor keeps 3D <= 10); off
        (None) - the normal speeds. Applies from the next target (legs already planned keep theirs)."""
        sc, b = self.sc, self._pace_base
        on = p is not None and p.get("on")
        sc.climb = max(b["climb"], min(10.0, float(p["up"]))) if on else b["climb"]
        sc.land_descent = max(b["land_descent"], min(10.0, float(p["dn"]))) if on else b["land_descent"]
        sc.land_descent_a = max(b["land_descent_a"], float(self.sc_live_dn_accel)) if on else b["land_descent_a"]
        sc.queue_v = max(b["queue_v"], min(10.0, float(p["queue"]))) if on else b["queue_v"]
        sc.ride_v = max(b["ride_v"], min(10.0, float(p["h"]))) if on else b["ride_v"]
        self.cruise_now = min(10.0, float(p["h"])) if on else None
        self._set_gov_vertical()
        self.extra["paced"] = bool(on)

    def gcs_held(self, at):
        """D69 step 1: "GCS" while the GCS's HOLD keeps us at this gate ("takeoff": on our pad before
        lifting off; "descent": over our pad before coming down), else None. Never after the RECALL
        (the mission end has its own rules)."""
        h = getattr(self, "gcs_hold", None)
        if h is None or h[1] != at or self.stop_after is not None or getattr(self, "mission_over", False):
            return None
        return "GCS" if self.clock() < h[0] else None

    @property
    def hold_listen_s(self):
        """T9-177: how long a spare listens for the GCS's HOLD after its JOB before lifting off
        (0 when the live planner's holds are off)."""
        lv = ((getattr(self, "cfg", None) or {}).get("swaps") or {}).get("live") or {}
        if not (lv.get("enabled") and lv.get("holds")):
            return 0.0
        return float(lv.get("hold_listen_s", 2.5))

    @property
    def sc_live_dn_accel(self):
        return float(((self.cfg.get("swaps") or {}).get("live") or {}).get("dn_accel_mps2", 2.0))

    # ----- roles -------------------------------------------------------------------------------
    def _roles_view(self):
        roles = {n: ("surveyor", i) for i, n in self.lane_names.items() if n}
        roles.update({n: ("relay", k) for k, n in self.relay_names.items() if n})
        self.view = _RoleView(self.plan, roles)

    def _apply_role_fence(self):
        """Decision 93 (T7r2): the fence guard judges a RELAY's stop point more cautiously."""
        if self.role == "relay" and self._relay_fence[0]:
            self.gov.fence_real_decel_mps2 = float(self._relay_fence[0])
            if self._relay_fence[1] is not None:
                self.gov.fence_react_s = float(self._relay_fence[1])
        else:
            self.gov.fence_real_decel_mps2, self.gov.fence_react_s = self._gov_fence

    def set_role(self, role, index):
        if (role, index) != (self.role, self.index):
            self.log.event(self.clock(), "role", node=self.name, role=role, index=index, was=[self.role, self.index])
        self.role, self.index = role, index
        if role == "surveyor":
            self.x = self.plan.lane_x[index]
            if self.t0 is not None:
                self.route = LineSchedule(self.x, self.plan.y_turn, *self.plan.route_args)
                for seg, v in getattr(self.near_route, "speeds", {}).items():
                    self.route.set_speed(seg, v)
        self._apply_role_fence()

    # ----- messages ----------------------------------------------------------------------------
    def messages(self):
        """Every message waiting; JOB and HANDOVER commands are taken here (T7r2's poll then
        ignores them: they carry no sortie number)."""
        out = SortieSurveyor.messages(self)
        for msg in out:
            p = msg.payload
            if msg.type == "COMMAND" and p.get("cmd") in ("JOB", "HANDOVER", "END"):
                self._on_swap_command(p)
            elif msg.type == "COMMAND" and p.get("cmd") == "PACE" and p.get("to") == self.name and \
                    p["seq"] > self._pace_seq:
                self._pace_seq = p["seq"]                # (D67: the newest only; a lost one is resent)
                self.set_pace(p)
                self.log.event(self.clock(), "pace_received", node=self.name, on=bool(p.get("on")), seq=p["seq"],
                               state=self.state)
            elif msg.type == "COMMAND" and p.get("cmd") == "HOLD" and p.get("to") == self.name and \
                    p["seq"] > self._hold_seq:
                # D69 step 1: the GCS's HOLD - wait at our take-off or descent gate until its time
                self._hold_seq = p["seq"]
                self.gcs_hold = (float(p["until"]), p.get("at"))
                self.log.event(self.clock(), "hold_received", node=self.name, until=p["until"], at=p.get("at"),
                               seq=p["seq"], state=self.state)
            elif msg.type == "COMMAND" and p.get("cmd") == "GRANT" and p.get("what") == "home" and \
                    self.name in p.get("to", ()):
                if (p.get("pads") or {}).get(self.name):
                    self.home_pad = tuple(p["pads"][self.name])      # the mission end: our pad
                    self.extra["pad"] = list(self.home_pad)
                if (p.get("ranks") or {}).get(self.name) is not None:
                    # T9-153: the GCS's go-home order after the mission end = our right of way at the
                    # pad gates (replaces a number left over from an earlier relief in this mission)
                    self.home_rank = p["ranks"][self.name]
                    self.extra["home_rank"] = self.home_rank
                if p.get("phase") == "wave" and not getattr(self, "end_wave_grant", False):
                    self.end_wave_grant = True          # (D63 step 3: home by T9's in-mission homing)
                if p.get("phase") == "formation" and not getattr(self, "end_formation", False):
                    # D63 step 4: the formation lands by T7r2's end-landing rules alone
                    self.end_formation = True
                    self.extra["home_yield"] = None
                    self.log.event(self.clock(), "end_formation_grant", node=self.name)
        return out

    def poll(self):
        """T7r2's poll (commands, gossip, battery) plus the roster."""
        SortieSurveyor.poll(self)
        self.sync_roster()

    def _on_swap_command(self, p):
        now = self.clock()
        if p["cmd"] == "JOB":
            if p["to"] == self.name and (self.job is None or p["num"] != self.job.get("num")) and \
                    self.state in ("ground", "ready") and p["num"] not in getattr(self, "_jobs_done", set()):
                self.job = p
                self.log.event(now, "job_received", node=self.name, num=p["num"], job_kind=p["job_kind"], pos=p["pos"])
            elif p["to"] == self.name and self.job is not None and p["num"] == self.job.get("num") and \
                    (abs(p["t0"] - self.job["t0"]) > 1e-6 or p.get("t0_final") != self.job.get("t0_final")):
                # the same job with the real START (it was sent before START with an estimate)
                became_final = bool(p.get("t0_final")) and not self.job.get("t0_final")
                self.job = p
                if p.get("t0_final"):
                    self.extra["t0"] = p["t0"]
                if self.t0 is None and p.get("t0_final") and p.get("job_kind") == "relay" and self.sc.relay_beside:
                    self.t0 = p["t0"]                    # (T9-64: START is now known)
                    self.line = Line(self.plan, self.t0, horizon_s=4000.0, sched=self.near_route)
                    self.log.event(now, "job_t0_update", node=self.name, num=p["num"], t0=round(p["t0"], 3))
                elif self.t0 is not None and (abs(self.t0 - p["t0"]) > 1e-6 or became_final):
                    self.t0 = p["t0"]
                    self.line = self.job_line(p)             # (T9-66: the real line from now on)
                    if getattr(self, "rider", None) is not None:
                        self.rider.line = self.line
                    self.log.event(now, "job_t0_update", node=self.name, num=p["num"], t0=round(p["t0"], 3))
        elif p["cmd"] == "END":
            self.end_cmd = getattr(self, "end_cmd", {})
            if p.get("to") == self.name and self.end_cmd.get(p["num"]) != p["branch"]:
                self.end_cmd[p["num"]] = p["branch"]
                self.log.event(now, "end_received", node=self.name, num=p["num"], branch=p["branch"],
                               state=self.state)
        elif p["cmd"] == "HANDOVER":
            if p["frm"] == self.name and self.handover is None and self.took_over_num() != p["num"]:
                self.handover = p
                self.log.event(now, "handover_received", node=self.name, num=p["num"], role="tired")
            if p["to"] == self.name and self.took_over is None and self.job is not None and \
                    self.job.get("num") == p["num"]:
                self.took_over = p
                self.log.event(now, "handover_received", node=self.name, num=p["num"], role="spare")

    def job_line(self, job):
        """T9-66 (smoke run 3, 570 s): the line as a spare flies by it. Until the GCS has chosen
        START (job t0_final) the line is AT REST for us, as it really is (the formation waits at
        y = 0): a spare that rode beside the line moving on the GCS's ESTIMATED START flew 150 m
        away from everyone, lost radio, was declared lost and its job was given to another spare."""
        t0 = job["t0"] if job.get("t0_final") else 1e12
        return Line(self.plan, t0, horizon_s=4000.0, sched=self.near_route)

    def took_over_num(self):
        return self.took_over.get("num") if self.took_over else None

    def sync_roster(self):
        """Adopt the newest roster (GCS heartbeat, or passed on in any drone's) and pass it on."""
        best = None
        for n in self.table.names():
            e = self.table.get(n)
            r = e.extra.get("roster") if e is not None and e.extra else None
            if r and (best is None or r[0] > best[0]):
                best = r
        if best is not None and best[0] > self.roster_v:
            self.roster_v = best[0]
            self.lane_names = {_key(k): v for k, v in best[1].items()}
            relays = {_key(k): v for k, v in best[2].items()}
            if relays != self.relay_names:
                self._roster_t = self.clock()   # (T9-32: only RELAY changes restart the quiet time)
            self.relay_names = relays
            self._roles_view()
            self.log.event(self.clock(), "roster", node=self.name, v=best[0])
            # a relay renamed by the roster (an inserted spare k + 0.5 becomes relay k once the old
            # relay k has climbed out): our key follows it - the rank does not change
            if self.role == "relay" and self.took_over is not None:
                mine = [k for k, n in self.relay_names.items() if n == self.name]
                if mine and mine[0] != self.index:
                    self.set_role("relay", mine[0])
            self.follow_lane_closeup()
        if self.roster_v:
            self.extra["roster"] = [self.roster_v, {str(k): v for k, v in self.lane_names.items()},
                                    {str(k): v for k, v in self.relay_names.items()}]

    def heartbeat_payload(self):
        hb = SortieSurveyor.heartbeat_payload(self)
        hb["role"] = self.role
        hb["slot"] = self.index
        return hb

    # ----- what T7r2's relay code needs, with the roster instead of the plan -----------------------
    counted_relays = SortieRelay.counted_relays
    keep_clear_of_suspects = SortieRelay.keep_clear_of_suspects
    _suspect_xy = SortieRelay._suspect_xy
    silent_relay_place = SortieRelay.silent_relay_place
    def window_open(self, now):
        """T9-7 at run time: may we join as a 5th relay now? Only if, from the shared schedule,
        five relays keep >= relay_room_m between them (and the first stays clear of the pads) for
        the next relay_window_s - the join, the duty change and the old relay's climb. (Dry run:
        a spare that joined with the line at rest, the chain short, pushed the last relay to
        19.3 m from lane 0's surveyor.)"""
        if self.t0 is None or now < self.t0 - 1.0 or not (self.job or {}).get("t0_final"):
            return False                      # (only with the START the GCS has chosen, not its estimate)
        last = getattr(self, "_win_cache", None)
        if last is not None and now - last[0] < 1.0:
            return last[1]
        ok = self.other_relay_job_idle(now) and self.five_fit(now, self.sc.relay_window_s)
        self._win_cache = (now, ok)
        return ok

    def other_relay_job_idle(self, now):
        """One relay handover at a time (task 2: no two relay handovers within 60 s), at run time
        too: no other inserted relay (key k + 0.5) on the roster, no relay heard "leaving", and
        the roster unchanged for relay_join_quiet_s (the chain has re-spaced). Review 1 dry run:
        job 1's spare, sent on the estimated START and held up behind job 2's spare, joined 2 s
        after job 2's old relay stopped counting: the chain went 5 -> 4 -> 5 within 3 s and two
        relays re-spacing at 7.5 m/s came 19.79 m apart."""
        if any(k != self.index and k != int(k) for k in self.relay_names):
            return False
        for n in self.relay_names.values():
            e = self.table.get(n) if n and n != self.name else None
            if e is not None and e.state == "leaving":
                return False
        return now - getattr(self, "_roster_t", -1e9) >= self.sc.relay_join_quiet_s

    HOME_QUEUE_STATES = ("riding_home", "home_corridor", "at_gate", "pad_approach", "relieved")

    def home_queue_ahead(self, now, paused=False):
        """T9-33: the name of a drone on its way home, within R_SAFE + follow_margin_m of us and
        within 10 m of our height, that is NEARER the corridor exit than we are (it goes first:
        only the one behind waits, so two can never wait for each other), else None. Dry run 15
        (1319 s, 19.89 m): two surveyors riding home at 70 m met where every ride home merges,
        the corridor mouth; one had slowed there at the end of its ride."""
        sc = self.sc
        if not sc.rule_home_queue:                    # (Review 6 item 2: the rule can be switched off)
            return None
        # (T9-43: within queue_battery_s of our cap we do not wait in a queue - the holds still
        # keep R_SAFE; dry run 24: 58 s of queueing took a drone 8 s past 0.9 x T_MAX)
        if sc.queue_battery_s > 0 and \
                (100.0 - self.battery_pct()) / 100.0 * self.params["T_MAX_BATTERY"] * 60.0 > sc.cap_s - sc.queue_battery_s:
            return None
        base = sc.r_safe + self.mcfg.get("follow_margin_m", 6.0)
        acc = self.cfg["accel_mps2"]
        t = self.drone.telemetry()
        ex = (sc.exit_x, max(-sc.home_exit_y, min(sc.home_exit_y, t.y)))
        mine = math.dist((t.x, t.y), ex)
        mouth = (sc.west_x, max(-sc.home_exit_y, min(sc.home_exit_y, t.y)))
        for n, (x, y, z, vx, vy, vz) in self.others(now, True).items():
            e = self.table.get(n)
            if e is None or e.state not in self.HOME_QUEUE_STATES or abs(z - t.z) > 10.0:
                continue
            d = math.dist((x, y, z), (t.x, t.y, t.z))
            if d < 1e-6 or math.dist((x, y), ex) >= mine:
                continue
            if (e.extra or {}).get("home_yield") == self.name and self.name < n:
                continue                                  # (T9-48: it already waits for us)
            # (dry run 17: two riders converging at ~13 m/s - the queue must start at a braking
            # distance, not at R_SAFE + 6 m: + closing x 1 s + closing^2 / 2a)
            u = ((x - t.x) / d, (y - t.y) / d, (z - t.z) / d)
            if math.dist((x, y), mouth) < 40.0:
                vx = vy = vz = 0.0          # (T9-43: rides home end - and stop - at the mouth)
            mvx, mvy, mvz = (sc.ride_v * u[0], sc.ride_v * u[1], 0.0) if paused else (t.vx, t.vy, t.vz)
            # (T9-42: paused, we judge as if already flying at ride speed toward it - else our
            # own speed of ~0 made the braking distance tiny and we resumed at once; dry run 23)
            closing = max(0.0, (mvx - vx) * u[0] + (mvy - vy) * u[1] + (mvz - vz) * u[2])
            if d < base + closing * 1.0 + closing * closing / (2.0 * acc):
                return n
        return None

    def yield_priority(self, other, e):
        """T9-39 (mutual hold, T7r2 decision 98): a drone still CLIMBING to the home layer yields
        (it holds its height); one already flying along the layer keeps going. True: we yield,
        False: the other does, None: the names decide. Dry run 21 (1360 s, 19.98 m): a relieved
        relay climbing out of the corridor and a surveyor at 70 m above it on its way home held
        for each other; by name the surveyor yielded, held still in the home stream, and the
        relay crept up to it at the yield margin."""
        if getattr(self, "end_formation", False):
            return None                  # (D63 step 4: T7r2's own rule - the names decide)
        back, out = self.sc.back_alt - 1.0, self.sc.out_alt - 1.0
        z = self.drone.telemetry().z
        # (T9-55: a drone taking off, still below 45 m, is climbing too)
        me_up = (self.state in ("leaving", "relieved") and z < back) or (self.state == "taking_off" and z < out)
        it_up = (e.state in ("leaving", "relieved") and e.z < back) or (e.state == "taking_off" and e.z < out)
        if me_up and not it_up:
            return True
        if it_up and not me_up:
            return False
        # T9-146: a drone descending onto its pad yields to one that is not (it can step back up
        # its own column, descent_yield_rate; the other's route may lead past that column)
        if self.mcfg.get("yield_climb_descent"):
            me_down, it_down = self.state == "landing", e.state == "landing"
            if me_down and not it_down:
                return True
            if it_down and not me_down:
                return False
        return None

    OUT_QUEUE_STATES = ("riding_out", "waiting_45", "descending_in", "riding_home", "outbound", "job_out")

    def hold_point(self, px, py, hd):
        """Review 2 (dry run 61): the point a QUEUED drone holds, never behind it. Dry run 61
        (1331 s, 19.87 m): a drone that started to wait at 9 m/s braked ~18 m past its frozen hold
        point and then flew BACK to it at 2.4 m/s - toward a drone closing on it from behind.
        Now: once we are past the point along our heading (hd, the direction we were going when
        the wait began), the point moves to where we are: we stop where braking ends, and never
        reverse. Returns the (x, y) to hold."""
        if hd is None:
            return px, py
        t = self.drone.telemetry()
        if (t.x - px) * hd[0] + (t.y - py) * hd[1] > 0.0:
            # T9-188 (b030 s2/s12, b030x s16: two drones 0.3-1.1 m apart at 74 m by the corridor mouth):
            # the point also moved forward on a DRIFT of a few cm (0.05 m/s while held 4 m behind a
            # drone): each hold-end let the drone creep on, the point followed it, and 20 such cycles in
            # 30 s took it from 4 m to 0.3 m. It moves only while we are really still braking.
            vmin = getattr(getattr(self, "sc", None), "hold_point_move_min_mps", None)
            if vmin is None or math.hypot(t.vx, t.vy) >= float(vmin):
                return t.x, t.y
        return px, py

    def relay_spare_queued(self, now):
        """T9-47: must we (a relay spare waiting at 45 m) wait in the out-queue now? Forgets the
        frozen hold point when not."""
        rq = getattr(self, "_rq_pause", None)
        ahead = None if self.took_over is not None else \
            self.out_queue_ahead(now, heading=rq[2] if rq is not None else None, anywhere=True)
        if ahead is None:
            self._rq_pause = None
        return ahead is not None

    def out_queue_ahead(self, now, heading=None, anywhere=False):
        """T9-38: a drone riding (out or home) within 10 m of our height IN FRONT of us (within 60
        degrees of our direction of travel) and inside a braking distance (R_SAFE + 6 m + closing
        x 1 s + closing^2 / 2a), else None. Head-on (each in front of the other): only the later
        name waits. Dry run 19 (1082 s, 19.96 m): two spares riding out at 45 m converged on the
        scaled line; the one in front slowed to join its worker and the other ran up behind it."""
        sc = self.sc
        if not sc.rule_out_queue:                     # (Review 6 item 2: the rule can be switched off)
            return None
        base = sc.r_safe + self.mcfg.get("follow_margin_m", 6.0)
        acc = self.cfg["accel_mps2"]
        t = self.drone.telemetry()
        tvx, tvy = (heading[0] * sc.ride_v, heading[1] * sc.ride_v) if heading is not None else (t.vx, t.vy)
        # (T9-42: paused, our direction from when we paused and the ride speed)
        sp = math.hypot(tvx, tvy)
        if sp < 1.0 or (t.x < sc.west_x - 7.0 and not anywhere):
            # (only in the forest: a ride restarted in the corridor steered for the line at once
            # and cut the fence corner - dry run 20; in the corridor the holds handle the traffic)
            return None
        for n, (x, y, z, vx, vy, vz) in self.others(now, True).items():
            e = self.table.get(n)
            if e is None or e.state not in self.OUT_QUEUE_STATES or abs(z - t.z) > 10.0:
                continue
            d = math.dist((x, y, z), (t.x, t.y, t.z))
            if d < 1e-6:
                continue
            ux, uy = (x - t.x) / d, (y - t.y) / d
            if (ux * tvx + uy * tvy) < 0.5 * sp:
                continue                                  # not in front of us
            so = math.hypot(vx, vy)
            if so > 1.0 and (-ux * vx - uy * vy) >= 0.5 * so and self.name < n:
                continue                                  # head-on: the later name waits
            if (e.extra or {}).get("home_yield") == self.name and self.name < n:
                continue                                  # (T9-48: it already waits for us - the later name waits)
            closing = max(0.0, (tvx - vx) * ux + (tvy - vy) * uy)
            if d < base + closing * 1.0 + closing * closing / (2.0 * acc):
                return n
        return None

    def relay_blend(self):
        """((rank, n) now, (rank, n) before, w 0..1) while we blend to a new place (T9-27), else None."""
        if self._blend is None:
            return None
        t0, f0, new = self._blend
        u = (self.clock() - t0) / max(1e-6, self.sc.respace_s)
        if u >= 1.0:
            self._blend = None
            return None
        return new, f0, u * u * (3.0 - 2.0 * u)

    def relay_target(self, now, exact=False):
        """SortieRelay.relay_target, with the place blended after a change of count or rank (T9-27)."""
        if self.role == "relay" and self.index is not None:
            try:
                keys = self.counted_relays(now)
                rn = (keys.index(self.index), len(keys))
            except ValueError:
                rn = None
            if rn is not None and self._rn is not None and rn != self._rn and self.t0 is not None:
                # start from where we are along the path NOW - the old place, or the point an
                # unfinished blend has reached (dry run 18: a count flicker 4 -> 3 -> 4 within
                # 0.2 s restarted from the OLD arrangement; the target jumped ~20 m)
                end = self.line_end(now)
                f0 = self.plan.relay_geo.frac(end, *self._rn)
                self._blend = (now, f0, rn)
                self.log.event(now, "relay_blend", node=self.name, frm=list(self._rn), to=list(rn), f0=round(f0, 3))
            self._rn = rn
        return SortieRelay.relay_target(self, now, exact=exact)

    def five_fit(self, now, horizon_s):
        """From the shared schedule: do the relays we count now (+ ourselves if we are not on the
        roster yet) keep >= relay_room_m between them - and from the line's west end - for the
        next horizon_s?"""
        geo, sc = self.plan.relay_geo, self.sc
        if self.t0 is None:
            return False
        n = len([k for k in self.relay_names if self.relay_names[k] not in self.lost]) + \
            (0 if self.index in self.relay_names else 1)
        t = now
        while t <= now + horizon_s + 1e-9:
            tau = min(max(0.0, t - self.t0), self.near_route.duration)
            y = self.near_route.ref(tau)[1]
            pts = geo.points((self.plan.x_near, y), n) + [(self.plan.x_near, y, geo.alt)]   # + the line's west end
            if min(math.dist(a[:2], b[:2]) for a, b in zip(pts, pts[1:])) < sc.relay_room_m:
                return False
            t += 1.0
        return True

    def handover_fit_s(self, now):
        """How long 5 relays must still fit from now: until our planned handover, then the duty
        change and the old relay's climb to relay_leave_z_m, + relay_leave_fit_s."""
        sc = self.sc
        need = sc.handover_s + (sc.leave_z - self.plan.alt) / sc.climb + sc.leave_fit_s
        h = (self.job or {}).get("handover_t")
        return need + (max(0.0, h - now) if h is not None else 0.0)

    def join_chain(self, from_pad=True):
        """SortieRelay.join_chain (out along the track at 45 m, along the chain path to above our
        place, "joining", room, down to 20 m) with the T9 window: we announce "joining" only
        while window_open() - until then we track our place at 45 m. Decision T9-18: while
        joining we BACK OFF (climb back to 45 m, "outbound": the others stop counting us) when 5
        relays would no longer fit for the rest of the handover; we try again in the next window.
        from_pad=False: a retry (we are already at 45 m over the chain)."""
        plan, m = self.plan, self.mcfg
        ga = m.get("start_accel_mps2")
        rate = self.drone.motion.rate_hz
        self.set_state("outbound")
        if from_pad:
            ty = track_y(self.pad, plan.track_m)
            self.fly_job_out(ty, plan.gate_x)                      # (T9-88)
        clear = self.params["R_SAFE"] + m["relay_sep_extra_m"]
        z = plan.out_alt
        t_join = self.clock()
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            (x, y, _z), (vx, vy), _r, _n = self.relay_target(now, exact=True)
            if self.stop_after is not None and self.state != "joining":
                self.step(self.gov.finish())
                self.log.event(self.clock(), "replacement_abandoned", node=self.name, key=self.index)
                self.set_state("waiting_home")
                return False
            if self.stop_after is not None:
                break
            if self.state != "joining":
                tt = self.drone.telemetry()
                if now - getattr(self, "_jw_log", -1e9) >= 5.0:
                    # (why we are not joining yet - for the dry-run analysis)
                    self._jw_log = now
                    self.log.event(now, "join_wait", node=self.name, key=self.index,
                                   off_m=round(math.hypot(tt.x - x, tt.y - y), 1),
                                   idle=self.other_relay_job_idle(now),
                                   fit=self.five_fit(now, self.sc.relay_window_s) if self.t0 is not None else None,
                                   t0_final=bool((self.job or {}).get("t0_final")))
                if math.hypot(tt.x - x, tt.y - y) < 5.0 and (self.window_open(now) or self.took_over is not None):
                    self.set_state("joining")
                    self.send_checked(x, y, z, velocity=(vx, vy, 0.0))
                elif self.relay_spare_queued(now):
                    # T9-47: a relay spare at 45 m queues like a rider (dry runs 29, 30: relay
                    # spares crossing the corridor mouth met surveyor spares riding out). The hold
                    # point is FROZEN where the wait began (dry run 36: sending our current
                    # position every step never braked - we drifted on at 3-4 m/s)
                    if getattr(self, "_rq_pause", None) is None:
                        spd = max(1e-6, math.hypot(tt.vx, tt.vy))
                        self._rq_pause = (tt.x, tt.y, (tt.vx / spd, tt.vy / spd) if spd > 1.0 else None)
                        self.log.event(now, "out_queue", node=self.name, relay_spare=True)
                    hx, hy = self.hold_point(self._rq_pause[0], self._rq_pause[1], self._rq_pause[2])
                    self._rq_pause = (hx, hy, self._rq_pause[2])       # (Review 2: never back)
                    self.send_checked(hx, hy, z, velocity=(0.0, 0.0, 0.0))
                elif tt.x > self.sc.west_x - 7.0 and x > self.sc.west_x - 7.0 and \
                        self.plan.fence.segment_inside((tt.x, tt.y), (x, y), 3.0):
                    # decision T9-32: in the forest (east of the corridor mouth), track our exact
                    # place with its full velocity - the planner's model, a pursuit at ride speed.
                    # Dry run 14: through the re-spacing lead logic the spare of the outermost
                    # relay lagged 20-43 m behind its place and missed its window by a pass.
                    self.send_checked(x, y, z, velocity=(vx, vy, 0.0))
                else:
                    (lx, ly, _lz), (lvx, lvy), _r, _n = self.relay_target(now)
                    self.send_checked(lx, ly, z, velocity=(lvx, lvy, 0.0))
                self._sleep_tick(rate)
                continue
            if self.took_over is None and not self.five_fit(now, self.handover_fit_s(now)):
                self.log.event(now, "join_backoff", node=self.name, key=self.index, z=round(z, 1))
                self.set_state("outbound")
                z = plan.out_alt
                continue
            room = all(math.hypot(o[0] - x, o[1] - y) >= clear for n, o in self.others(now).items()
                       if abs(o[2] - plan.alt) < 5.0)
            tt = self.drone.telemetry()
            over = math.hypot(tt.x - x, tt.y - y) < 3.0
            if (room and over) or z < plan.out_alt - 0.1:
                z = max(plan.alt, z - m["descent_mps"] / rate)
            self.send_checked(x, y, z, velocity=(vx, vy, 0.0 if z in (plan.alt, plan.out_alt) else -m["descent_mps"]))
            if z <= plan.alt and abs(self.drone.telemetry().z - plan.alt) < 1.0:
                break
            self._sleep_tick(rate)
        self.log.event(self.clock(), "relay_joined", node=self.name, key=self.index, join_s=round(self.clock() - t_join, 2))
        self.set_state("on_station")
        return True

    @property
    def west_name(self):
        return self.lane_names.get(0) or self.plan.westmost

    def _counted_after_start(self, now, keys, roster):
        """SortieRelay._counted_after_start with the roster's west-end surveyor and the T9 chain
        states (a relay climbing out after its handover, "leaving", still counts)."""
        west = self.west_name
        chain = [GCS] + [self.relay_names[k] for k in sorted(self.relay_names)] + [west]
        sus = self.suspected(chain, now, SWAP_CHAIN_STATES + ("sweeping",))
        for key, name in roster.items():
            if name == self.name or name in sus:
                continue
            e = self.table.get(name)
            if e is not None and e.state not in SWAP_CHAIN_STATES and self.silent_for(e, now) <= 1.0:
                continue
            keys.add(key)
        return keys

    def line_end(self, now, dt=0.0):
        """SortieRelay.line_end with the roster's west-end surveyor."""
        if self.t0 is None:
            return self.plan.x_near, 0.0
        tau = min(max(0.0, now + dt - self.t0), self.stop_tau(self.near_route))
        x, y, *_ = self.near_route.ref(tau)
        dev = self.mcfg.get("relay_follow_dev_m")
        e = self.table.get(self.west_name) if dev else None
        if e is not None and e.state in ("sweeping", "stopping", "waiting_home") and now - e.recv_t <= 1.0:
            t_sent = min(max(0.0, e.sent_t - self.t0), self.stop_tau(self.near_route))
            ey = e.y + y - self.near_route.ref(t_sent)[1]
            if e.state == "waiting_home":
                ey = e.y
            yt = self.near_route.y_turn
            ey = max(-yt, min(yt, ey))
            if math.hypot(e.x - x, ey - y) > dev:
                return self.plan.x_near, ey
        return x, y

    def lane_rank(self, now):
        """T9: the lane is the one the roster gives us (no closing up: a lost surveyor's lane is
        refilled by a spare)."""
        return self.index if self.role == "surveyor" else 0

    def send_checked(self, x, y, z, velocity=None, acceleration=None):
        lead = self.radio_leash(x, y, z, velocity)
        if lead is not None:
            x, y, z, velocity, acceleration = lead[0], lead[1], lead[2], lead[3], None
        return MissionDrone.send_checked(self, x, y, z, velocity=velocity, acceleration=acceleration)

    def vertical(self, z, speed, tol=0.5, accel=None):
        """D64 a: every climb we command at swaps.climb_mps (5 m/s): a climb asked for at the mission's
        standard rate (mission.climb_mps, 2.5 - the shared T7r2 code) goes at our rate; descents and
        any other rate (the slow yield climb, T9-103) unchanged."""
        base = getattr(self, "_climb_base", None)
        if base is not None and abs(speed - base) < 1e-9 and z > self.drone.telemetry().z + 0.5:
            speed = self.sc.climb
        # T9-192: a climb ending near the height limit slows down before its top (see climb_top_speed)
        sc = self.sc
        g, ca = getattr(sc, "climb_top_guard_m", None), getattr(sc, "climb_top_accel", None)
        if (accel is None and g is not None and ca is not None and z > self.drone.telemetry().z + 0.5
                and z >= sc.z_max - g):
            accel = ca
        return MissionDrone.vertical(self, z, speed, tol=tol, accel=accel)

    LEASH_STATES = ("job_out", "riding_out", "waiting_45", "riding_home", "home_corridor")

    def _linked(self, p, nodes, conn, r):
        gx, gy, gz = (list(self.plan.gcs_xyz) + [0.0])[:3]
        if math.dist(p, (gx, gy, gz)) <= r:
            return True
        return any(math.dist(p, nodes[n]) <= r for n in conn)

    def radio_leash(self, x, y, z, velocity):
        """T9 Review 8 item 1 (run time; D48 b: 100 % connectivity for every airborne drone, spares
        included). A spare in transit, or a relieved drone on its way home, never flies to where
        no CONNECTED drone hears it. From our own radio table only (heard positions, at most
        leash_heard_s old): the drones that reach the GCS through each other with links of at most
        leash_link_m (0.95 x R_COMM - a margin, D46). If the point we are about to command - or
        where our motion takes us in leash_ahead_s - has no such link, we hold where we are (the
        hold point never moves back, Review 2); if we have lost the link already (the chain moved
        away), we fly toward the nearest connected drone at our own height until we have it again.
        The safety hold guards every step. b015: spares riding out late (re-timed, or late on
        their ride) cut off 2.5 s in 7 of 12 runs (drone 4 at ~1,204 s, 102 m from the relays).
        Returns (x, y, z, velocity) to command instead, or None (unchanged)."""
        sc = getattr(self, "sc", None)
        if sc is None or not getattr(sc, "radio_leash", False) or self.state not in self.LEASH_STATES:
            if getattr(self, "_leash", None) is not None:
                self._leash = None
            return None
        now = self.clock()
        r = sc.leash_link_m
        air = self.fcfg["airborne_above_m"]
        nodes = {}
        for n in self.table.names():
            if n in (self.name, GCS) or n in self.lost:
                continue
            e = self.table.get(n)
            if e is not None and now - e.recv_t <= sc.leash_heard_s and e.z > air:
                nodes[n] = (e.x, e.y, e.z)
        gx, gy, gz = (list(self.plan.gcs_xyz) + [0.0])[:3]
        conn = {n for n, p in nodes.items() if math.dist(p, (gx, gy, gz)) <= r}
        todo = list(conn)
        while todo:
            a = todo.pop()
            for b, p in nodes.items():
                if b not in conn and math.dist(nodes[a], p) <= r:
                    conn.add(b)
                    todo.append(b)
        t = self.drone.telemetry()
        cur = (t.x, t.y, t.z)
        ahead = (t.x + t.vx * sc.leash_ahead_s, t.y + t.vy * sc.leash_ahead_s, t.z)
        if self._linked((x, y, z), nodes, conn, r) and self._linked(ahead, nodes, conn, r):
            if getattr(self, "_leash", None) is not None:
                self.log.event(now, "radio_leash_end", node=self.name, held_s=round(now - self._leash[3], 2))
                self._leash = None
            return None
        if self._linked(cur, nodes, conn, r):
            lp = getattr(self, "_leash", None)
            if lp is None or lp[2] == "back":
                sp = max(1e-6, math.hypot(t.vx, t.vy))
                lp = self._leash = [t.x, t.y, (t.vx / sp, t.vy / sp) if sp > 0.5 else None, now]
                self.log.event(now, "radio_leash", node=self.name, state=self.state, x=round(t.x, 1),
                               y=round(t.y, 1), why="hold", target=[round(x, 1), round(y, 1)])
            hx, hy = self.hold_point(lp[0], lp[1], lp[2])
            lp[0], lp[1] = hx, hy
            return hx, hy, t.z, (0.0, 0.0, 0.0)
        # cut off already: back toward the nearest connected drone (or the GCS), to within 0.8 x r
        pts = [nodes[n] for n in conn] + [(gx, gy, gz)]
        q = min(pts, key=lambda p: math.dist(p[:2], cur[:2]))
        dxy = math.dist(q[:2], cur[:2])
        if getattr(self, "_leash", None) is None or self._leash[2] != "back":
            self._leash = [t.x, t.y, "back", now]
            self.log.event(now, "radio_leash", node=self.name, state=self.state, x=round(t.x, 1), y=round(t.y, 1),
                           why="back", toward=[round(q[0], 1), round(q[1], 1)])
        keep = 0.8 * r
        if dxy <= keep:
            return t.x, t.y, t.z, (0.0, 0.0, 0.0)
        f = (dxy - keep) / dxy
        return t.x + (q[0] - t.x) * f, t.y + (q[1] - t.y) * f, t.z, (0.0, 0.0, 0.0)

    def landing_order(self):
        return []

    def trickle_rank(self, name):
        """Who goes first at a pad gate: the order the GCS sent us home in (heartbeat 'home_rank')."""
        if name == self.name:
            r = self.home_rank
        else:
            e = self.table.get(name)
            r = (e.extra or {}).get("home_rank") if e is not None else None
        return r if r is not None else 10 ** 6

    # ----- the life of a drone ------------------------------------------------------------------
    def run(self):
        while not self.stop_event.is_set():
            if self.role in ("surveyor", "relay") and self.k == 0:
                # a formation drone: the T7r2 launch (sortie 1)
                self.set_state("ground")
                self.wait_for(lambda: self.launch_grant is not None or self.mission_over, "launch grant")
                if self.launch_grant is None:
                    break
                self.begin_sortie(self.launch_grant)
                self.take_off()
                self.fly_out()
                if self.role == "surveyor":
                    self._start_line()          # (a relay holds its place before START itself)
                why = self.work()
            else:
                self.set_state("ready" if self.k else "ground")
                self.wait_for(lambda: self.job is not None or self.mission_over, "job")
                if self.job is None:
                    break
                why = self.fly_job()
            if why == "grounded":
                break                           # T9-131: recalled before lift-off: stay on the pad
            if why == "relieved":
                self.go_home_relieved()
                self.swap_battery()
                self.set_role("spare", None)
                continue
            # recalled (mission end): the T7r2 trickle home
            self.trickle_home()
            break
        self._idle()

    def _start_line(self):
        self.wait_for(lambda: self.t0 is not None or self.stop_after is not None, "START")
        if self.t0 is not None and self.line is None:
            self.line = Line(self.plan, self.t0, horizon_s=4000.0, sched=self.near_route)

    # ----- working ----------------------------------------------------------------------------
    def work(self):
        """Our duty until relieved ("relieved") or recalled ("recalled")."""
        if self.role == "relay":
            return self.relay_work()
        return self.surveyor_work()

    def _offset_now(self, now):
        """Our x offset from our route's lane: lane_off (a close-up moved us to another lane,
        Review 1 item 3b) plus what is left of a slide (beside mode, or the close-up itself)."""
        if not self.slide:
            return self.lane_off
        t_s, off = self.slide
        sc = self.sc
        (dx, _y) = leg_xy((off, 0.0), (0.0, 0.0), sc.slide_v, sc.slide_a, sc.slide_a, now - t_s)
        if abs(dx) < 1e-3 and now > t_s:
            self.slide = None
            return self.lane_off
        return self.lane_off + dx

    def follow_lane_closeup(self):
        """Review 1 item 3b (degrade): the GCS closed the line up (a lane it could not relieve in
        time was given up; the lanes east of it moved one lane west). If the roster now gives us
        another lane, we slide there at slide_mps on the same schedule (our neighbours slide the
        same way at the same time, so the line keeps its spacing)."""
        if self.role != "surveyor" or self.state not in ("sweeping", "stopping"):
            return
        mine = [k for k, n in self.lane_names.items() if n == self.name]
        if not mine or mine[0] == self.index:
            return
        new = mine[0]
        now = self.clock()
        d = self.plan.lane_x[new] - self.plan.lane_x[self.index]
        cur = self._offset_now(now)
        self.lane_off += d
        self.slide = (now, cur - self.lane_off)          # from where we are now to the new lane
        self.log.event(now, "lane_closeup", node=self.name, frm=self.index, to=new, shift_m=round(d, 1))
        route = self.route                    # (keep our route - its turns and speeds - and fly it
        self.set_role("surveyor", new)        #  lane_off to the side; set_role would rebuild it)
        self.route = route

    def surveyor_work(self):
        """MissionSurveyor.on_station (the shared line schedule, D29 resync, RECALL stop) on our
        roster lane, ending when our HANDOVER comes ("relieved")."""
        d, alt = self.drone, self.plan.alt
        rate = d.motion.rate_hz
        self._last_sweep_t = None
        if self.t0 is None:
            self.set_state("waiting_home")
            return "recalled"
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            if self.handover is not None:
                return "relieved"
            if now < self.t0:
                self.send_checked(self.x, 0.0, alt, velocity=(0.0, 0.0, 0.0))
                self._sleep_tick(rate)
                continue
            if self.state not in ("sweeping", "stopping"):
                self.set_state("sweeping")
            if self.stop_after is not None and self.state == "sweeping":
                self.set_state("stopping", stop_tau=round(self.stop_tau(self.route), 3))
            tau, end = now - self.t0, self.stop_tau(self.route)
            off = self._offset_now(now)
            if tau >= end:
                x, y, *_ = self.route.ref(end)
                self.send_checked(x + off, y, alt, velocity=(0.0, 0.0, 0.0))
                if self.settled() and not self.slide:
                    self.step(self.gov.finish())
                    self.set_state("waiting_home", x=round(x, 2), y=round(y, 2))
                    return "recalled"
            else:
                x, y, vx, vy, ax, ay, seg, _c = self.route.ref(tau)
                if seg != self.resync.seg:
                    self.on_turn(seg, now)
                    dt = 0.0
                else:
                    dt = max(0.0, now - (self._last_sweep_t or now))
                self._last_sweep_t = now
                x, y, vx, vy, ax, ay = self.resync.target(x, y, vx, vy, ax, ay, dt)
                svx = 0.0
                if self.slide:
                    off2 = self._offset_now(now + 0.25)
                    svx = (off2 - off) / 0.25
                self.extra["lane"] = self.index
                self.send_checked(x + off, y, alt, velocity=(vx + svx, vy, 0.0), acceleration=(ax, ay, 0.0))
            self._sleep_tick(rate)
        return "recalled"

    def relay_work(self):
        """SortieRelay.on_station on our roster key, ending when our HANDOVER comes."""
        from mission.planner import PlanError
        rate = self.drone.motion.rate_hz
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            if self.handover is not None:
                return "relieved"
            if self.t0 is not None:
                self.extra["started"] = True
            if self.stop_after is not None:
                done = self.t0 is None or now - self.t0 >= self.stop_tau(self.near_route) + 1.0
                if getattr(self.sc, "end_d63", False) and (self.state == "waiting_home" or (done and self.settled())):
                    # D63: we wait for GO HOME ON our place, still flying it: when a relay that
                    # cannot last leaves in the first wave (the GCS takes it off the roster), the
                    # chain re-spaces to 3 (D50) around the stopped line
                    if self.state != "waiting_home":
                        self.set_state("waiting_home")
                    if "home" in self.grants:
                        self.step(self.gov.finish())
                        return "recalled"
                elif done and self.settled():
                    self.step(self.gov.finish())
                    self.set_state("waiting_home")
                    return "recalled"
            try:
                (x, y, z), (vx, vy), rank, n = self.relay_target(now)
            except PlanError as exc:
                t = self.drone.telemetry()
                self.log.event(now, "relay_target_error", node=self.name, error=str(exc))
                (x, y, z), (vx, vy), rank, n = (t.x, t.y, self.plan.alt), (0.0, 0.0), 0, self._last_n
            if n != self._last_n:
                if self._last_n is not None:
                    self.respace.append((round(now, 2), n))
                    self.log.event(now, "relay_respace", node=self.name, n=n, rank=rank, was=self._last_n)
                self._last_n = n
            self.extra["chain_n"] = n
            if self.state not in ("on_station", "joining", "waiting_home"):
                self.set_state("on_station")
            z, vz = self._end_wait_height(now, z)        # (T9-157: off the roster at the end: wait above the chain)
            self.send_checked(x, y, z, velocity=(vx, vy, vz))
            self._sleep_tick(rate)
        return "recalled"

    def _end_wait_height(self, now, z_place):
        """T9-157 (plain bug; dry batch b019 seeds 2, 4, 11 at ~1,935 s, 14.9 m): at the mission end
        the relay that cannot last is taken off the roster and waits for its GO HOME while the
        other three re-space (T9-147: it may leave only once they keep the radio path without
        it). It waited IN the chain, at the chain's height - and the next relay's new place (rank
        2 of 3) is only 0.05 x the chain's length from its old one (rank 3 of 4): the neighbour
        flew to 15 m beside it. Now, once we are off the roster after the mission end, we climb
        straight up over our place and wait there, R_SAFE + buffer + end.relay_wait_gap_m under
        the home layer (49 m with today's values: 29 m above the chain, 25 m under the home
        riders); on GO HOME we climb the rest. If the roster takes us back (T9-147: "stays") we
        come down again at the same rate. Returns (height to command, its rate)."""
        sc = self.sc
        last, self._end_wait_t = getattr(self, "_end_wait_t", None), now
        zc = getattr(self, "_end_wait_z", None)
        off = (self.stop_after is not None and getattr(sc, "end_d63", False)
               and getattr(sc, "end_relay_wait_high", False) and self.role == "relay"
               and self.relay_names.get(self.index) != self.name)
        if zc is None and not off:
            return z_place, 0.0
        goal = z_place
        if off:
            r = self.params["R_SAFE"]                    # (the run-time value: R_SAFE + buffer, D57 b)
            high = sc.back_alt - r - sc.end_relay_wait_gap_m
            if high >= z_place + r:                      # (else the layers leave no safe height: stay)
                goal = high
        if zc is None:
            zc = z_place
            self.log.event(now, "end_relay_wait_high", node=self.name, z=round(goal, 1))
        step = sc.climb * (max(0.0, now - last) if last is not None else 0.0)
        new = min(goal, zc + step) if goal >= zc else max(goal, zc - step)
        vz = 0.0 if abs(new - goal) < 1e-6 else (sc.climb if goal > zc else -sc.climb)
        self._end_wait_z = new if (off or abs(new - z_place) > 1e-6) else None
        return new, vz

    # ----- a job: out, in place, take over -------------------------------------------------------
    def fly_job(self):
        """Fly the JOB: take off, out, in place; on the HANDOVER take the duty and work.
        Returns what work() returns, or "recalled" if the mission ended first."""
        job = self.job
        self._jobs_done = getattr(self, "_jobs_done", set()) | {job["num"]}
        self.k = max(self.k, 1)
        self.grants = {"launch"}
        self.handover, self.took_over, self.slide = None, None, None
        self.stop_after, self.home = None, None
        self.t0 = job["t0"]
        # (our START time goes into our heartbeat - where the formation's T7r2 gossip takes it -
        # only once the GCS has chosen it: dry run, a spare's estimate started the line early)
        self.extra.update(sortie=self.k, t0=self.t0 if job.get("t0_final") else None, started=True, recall=None)
        self.near_route = LineSchedule(self.plan.x_near, self.plan.y_turn, *self.plan.route_args)
        for seg, v in (job.get("speeds") or {}).items():
            self.near_route.set_speed(int(seg), v)
        if job.get("turns_go"):
            self.apply_turns(dict(job["turns_go"], sortie=self.k))
        self.line = self.job_line(job)
        self._last_n, self._recall_keys = None, None
        self._end_hold = None                               # (D63)
        kind, pos = job["job_kind"], _key(job["pos"])
        if getattr(self.sc, "recall_no_late_launch", True) and self.mission_over:
            return self._grounded()           # T9-131: the mission is over: never start a job
        self.log.event(self.clock(), "job_start", node=self.name, num=job["num"], job_kind=kind, pos=pos)
        self.extra["job"] = job["num"]
        if kind == "relay" and self.sc.relay_beside:
            return self._relay_beside_job(job, pos)
        if kind == "relay":
            self.set_role("relay", pos + 0.5)
            if self.take_off() == "grounded":
                return self._grounded()                 # (T9-131)
            self.set_state("job_out")
            first = True
            while True:
                joined = self.join_chain(from_pad=first)
                first = False
                if not joined:
                    return "recalled"
                self.set_state("in_place")
                self.relay_names.setdefault(pos + 0.5, self.name)
                # hold our place (as relay key + 0.5) until the HANDOVER makes us relay `pos`
                r = self._relay_wait_takeover()
                if r == "backoff":
                    self.set_state("outbound")              # (the others stop counting us)
                    if self.relay_names.get(pos + 0.5) == self.name:
                        self.relay_names.pop(pos + 0.5, None)
                    continue
                if r != "took_over":
                    return r
                break
            # the duty is ours; we stay relay pos + 0.5 until the roster renames us (the old relay
            # is climbing out on its place, still counted until relay_leave_z_m)
            return self.relay_work()
        # a surveyor job
        self.set_role("spare", None)
        if self.take_off() == "grounded":
            return self._grounded()                     # (T9-131)
        r = self._surveyor_out(job)
        if r != "in_place":
            return r
        r = self._surveyor_wait_takeover(job)
        if r != "took_over":
            return r
        self.set_role("surveyor", pos)
        self.lane_off = 0.0
        self.route = LineSchedule(self.x, self.plan.y_turn, *self.plan.route_args)
        for seg, v in self.near_route.speeds.items():
            self.route.set_speed(seg, v)
        if job.get("turns_go"):
            self.route.set_turn_y(job["turns_go"]["from_seg"], job["turns_go"]["y"], cut=job["turns_go"].get("cut", False))
        self.resync = PassResync(self.mcfg["catchup_mps"])
        self.resync.seg = self.route.segment_at(max(0.0, self.clock() - self.t0))
        self.slide = (self.clock() + self.sc.slide_wait_s, float(job.get("side_m", 0.0)))
        self.set_state("sweeping")
        return self.surveyor_work()

    def _recalled(self):
        """True once the RECALL (or MISSION_DONE) has reached us."""
        return getattr(self, "stop_after", None) is not None or bool(getattr(self, "mission_over", False))

    def _grounded(self):
        """T9-131: the RECALL came before we lifted off for our job: we stay on our pad, a spare
        again ("ready", on the ground - the GCS's landing trickle does not wait for us)."""
        self.set_role("spare", None)
        self.set_state("ready")
        return "grounded"

    def _end_branch(self, job):
        """D63: the GCS's END decision for our job, "back" or "finish" (None when D63 is off).
        It is sent with the RECALL; until it arrives we brake and hold where we are, at most
        end_wait_s, then go back (the safe default: the tired drone stays on its place)."""
        sc = self.sc
        if not getattr(sc, "end_d63", False) or job is None:
            return None
        self.end_cmd = getattr(self, "end_cmd", {})
        num = job["num"]
        rate = self.drone.motion.rate_hz
        t_w, hold = self.clock(), None
        while not self.stop_event.is_set() and num not in self.end_cmd and self.clock() - t_w < sc.end_wait_s:
            self.poll()
            tt = self.drone.telemetry()
            if hold is None and math.hypot(tt.vx, tt.vy) < 0.5:
                hold = (tt.x, tt.y, tt.z)
            if hold is None:
                self.step(self.gov.brake())
            else:
                self.send_checked(*hold, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(rate)
        br = self.end_cmd.get(num, "back")
        self.log.event(self.clock(), "end_branch", node=self.name, num=num, branch=br, state=self.state,
                       waited_s=round(self.clock() - t_w, 2), heard=num in self.end_cmd)
        return br

    def _end_finish_out(self, job):
        """D63 "finish" (the spare): the swap is completed beside the STOPPED line. At the ride
        height: still in the corridor, ride the frozen scaled line to over our lane (the in-mission
        ride, inside the V); then straight inside the area to beside our worker's stop point (our
        job's side offset, as in the mission); wait there until the line has stopped; down to the
        sweep height ("in_place"). The GCS then hands over; the worker climbs out and goes home,
        and we slide into its place (fly_job / surveyor_work, as in the mission). The safety hold
        guards every step."""
        sc, plan = self.sc, self.plan
        rate = self.drone.motion.rate_hz
        x_lane = plan.lane_x[_key(job["pos"])]
        bx = x_lane + float(job.get("side_m", 0.0))
        sched = self.near_route
        tau_stop = self.stop_tau(sched) if self.t0 is not None else 0.0
        ys = sched.ref(tau_stop)[1] if self.t0 is not None else 0.0
        t_stop = (self.t0 or self.clock()) + tau_stop
        t = self.drone.telemetry()
        self.log.event(self.clock(), "end_finish_out", node=self.name, num=job["num"], to=[round(bx, 1), round(ys, 1)],
                       x=round(t.x, 1), y=round(t.y, 1), z=round(t.z, 1), state=self.state)
        self.step(self.gov.finish())
        self.set_state("riding_out")
        z = plan.out_alt
        if t.z < z - 0.5:
            self.vertical(z, self.mcfg["climb_mps"])
        num = job["num"]
        undone = lambda: self.end_cmd.get(num) == "back"        # (the GCS gave the finish up: lost, time-out)
        if t.x < sc.west_x:
            rider = Rider(sc, _FrozenLine(sc.c * ys, sc.c), "out", self.clock(), t.x, t.y, bx, 0.0, t.vx, t.vy)
            self.rider = rider
            while not self.stop_event.is_set() and rider.phase == "ride" and not rider.done and not undone():
                self.poll()
                now = self.clock()
                while rider.t < now - 1e-6 and rider.phase == "ride":
                    rider.step(min(0.1, now - rider.t))
                self.send_checked(rider.x, rider.y, z, velocity=(rider.vx, rider.vy, 0.0))
                self._sleep_tick(rate)
        if not undone():
            self.path_abort = undone
            try:
                self.fly_path([(bx, ys)], z)
            finally:
                self.path_abort = None
        if undone():
            return self._end_finish_undone(job, z)
        self.set_state("waiting_45")
        while not self.stop_event.is_set() and self.clock() < t_stop + 2.0:
            self.poll()
            if undone():
                return self._end_finish_undone(job, z)
            self.send_checked(bx, ys, z, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(rate)
        self.set_state("descending_in")
        self.vertical(plan.alt, sc.descent)
        self._end_hold = (bx, ys)
        self.set_state("in_place")
        self.log.event(self.clock(), "end_finish_in_place", node=self.name, num=job["num"])
        return "in_place"

    def _end_finish_undone(self, job, z):
        """D63: the GCS gave our finish up (it lost us, or we were not in place in time): we are a
        spare going back after all - ride home to the corridor exit and wait for GO HOME there."""
        self.log.event(self.clock(), "end_finish_undone", node=self.name, num=job["num"])
        self.step(self.gov.finish())
        self._recall_ride_home(z)
        self.set_state("waiting_home")
        return "recalled"

    def _surveyor_out(self, job):
        """Out to beside our worker at 45 m, then down to 20 m when it is time. Returns
        "in_place" or "recalled"."""
        sc, plan = self.sc, self.plan
        rate = self.drone.motion.rate_hz
        ga = self.mcfg.get("start_accel_mps2")
        ty = track_y(self.pad, plan.track_m)
        self.set_state("job_out")
        # (T9-88; T9-168: the plan may make us wait for the ride wait_back_m back from the exit)
        self.fly_job_out(ty, sc.exit_x - (float(job.get("wait_back_m") or 0.0) if sc.ride_slack_s > 0 else 0.0))
        if self.stop_after is not None or self.mission_over:
            if self._end_branch(job) == "finish":
                return self._end_finish_out(job)                   # (D63)
            self.set_state("waiting_home")
            return "recalled"
        # T9-111: hover at the corridor exit until the plan's ride start (the plan has ride_slack_s
        # there): a spare up to that late still starts its ride - and catches its line pass - on time
        rt = (self.job or job).get("ride_t")
        if rt:
            if self.clock() < rt:
                rate = self.drone.motion.rate_hz
                t = self.drone.telemetry()
                hx, hy = t.x, t.y
                self.log.event(self.clock(), "ride_wait", node=self.name, wait_s=round(rt - self.clock(), 2))
                while not self.stop_event.is_set() and self.clock() < float((self.job or job).get("ride_t") or 0.0):
                    self.poll()
                    if self.stop_after is not None or self.mission_over:
                        if self._end_branch(job) == "finish":
                            return self._end_finish_out(job)       # (D63)
                        self.set_state("waiting_home")
                        return "recalled"
                    self.send_checked(hx, hy, plan.out_alt, velocity=(0.0, 0.0, 0.0))
                    self._sleep_tick(rate)
            else:
                self.log.event(self.clock(), "ride_late", node=self.name, late_s=round(self.clock() - rt, 2))
        x_lane = plan.lane_x[_key(job["pos"])]
        side, delay = float(job.get("side_m", 0.0)), float(job.get("delay_s", 0.0))
        t = self.drone.telemetry()
        lock_dx = float(job.get("lock_dx_m") or 0.0)                 # (T9-166: the plan's lock-on point)
        rider = Rider(sc, self.line, "out", self.clock(), t.x, t.y, x_lane + side, delay, lock_dx=lock_dx)
        self.rider = rider
        self.set_state("riding_out")
        z = plan.out_alt
        down_t = float(job["down_t"])
        last = self.clock()
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            if self.stop_after is not None or self.mission_over:
                # T9-122, widened by T9-125: ANY part of the ride out (riding to the lane, waiting
                # over it to slot in, slotting in) - b012 s8: spare 14 was waiting over its lane
                # ("join") when the RECALL came, hovered there out of radio range, and the trickle
                # waited for it for the rest of the run (5 of 12 runs)
                if sc.recall_lane_holder and self.took_over is not None:
                    # T9-129: our HANDOVER came already (an early handover: the tired drone has left),
                    # so the lane is OURS and nobody else fills its gap in the stopped line
                    self._recall_to_lane(x_lane, z)
                    return "recalled"
                if self._end_branch(job) == "finish":
                    return self._end_finish_out(job)       # (D63: the swap is finished)
                ride_phases = ("ride", "join", "take") if sc.recall_home_all_phases else ("ride",)
                if sc.recall_ride_home and rider.phase in ride_phases and self.state == "riding_out":
                    self._recall_ride_home(z)                # (T9-122)
                elif sc.recall_home_beside and self.state in ("waiting_45", "descending_in"):
                    self._recall_climb_home()                # (T9-128)
                self.step(self.gov.finish())
                self.set_state("waiting_home")
                return "recalled"
            dt = max(0.0, now - last)
            last = now
            down_t = float(self.job["down_t"])           # (the GCS may correct it once START is known)
            # the reference point moves on in sim time (several small steps if we were late)
            while rider.t < now - 1e-6:
                rider.step(min(0.1, now - rider.t))
            if rider.done and self.state == "riding_out":
                self.set_state("waiting_45")
                self.log.event(now, "in_trail", node=self.name, num=job["num"])
            if self.state == "riding_out":
                op = getattr(self, "_out_pause", None)
                rs = math.hypot(rider.vx, rider.vy)
                # (T9-53: not paused, judge by where the RIDE is about to take us - dry run 45: a rider
                # starting from rest, < 1 m/s, never checked what was in front of it)
                hd = op[2] if op is not None else ((rider.vx / rs, rider.vy / rs) if rs > 0.5 else None)
                ahead = self.out_queue_ahead(now, heading=hd)
                if ahead is not None:
                    # decision T9-38: a spare riding out pauses behind another rider in front of it
                    if getattr(self, "_out_pause", None) is None:
                        tt = self.drone.telemetry()
                        spd = max(1e-6, math.hypot(tt.vx, tt.vy))
                        self._out_pause = (tt.x, tt.y, (tt.vx / spd, tt.vy / spd))
                        self.log.event(now, "out_queue", node=self.name, behind=ahead)
                    self.extra["home_yield"] = ahead
                    e2 = self.table.get(ahead)
                    if e2 is not None and len(self._out_pause) < 4:
                        tt = self.drone.telemetry()
                        dd = max(1e-6, math.hypot(e2.x - tt.x, e2.y - tt.y))
                        if ((tt.x - e2.x) * e2.vx + (tt.y - e2.y) * e2.vy) / dd > 1.0:
                            # T9-49: it is coming TOWARD us on the same rail (the scaled line):
                            # waiting in place blocks it - step 25 m east, over the forest
                            # (east of the ONCOMING drone's track, not of our own position: the
                            # rails differ by lane - dry run 38, 25 m from us was 14 m from it)
                            ax = max(tt.x, e2.x) + sc.r_safe + 5.0
                            if self.plan.fence.depth(ax, tt.y) > 5.0:
                                self._out_pause = (ax, tt.y, self._out_pause[2], True)
                                self.log.event(now, "out_step_aside", node=self.name, other=ahead)
                    if len(self._out_pause) < 4:                     # (not a T9-49 step aside)
                        hx, hy = self.hold_point(self._out_pause[0], self._out_pause[1], self._out_pause[2])
                        self._out_pause = (hx, hy, self._out_pause[2])   # (Review 2: never back)
                    self.send_checked(self._out_pause[0], self._out_pause[1], z, velocity=(0.0, 0.0, 0.0))
                    self._sleep_tick(rate)
                    continue
                if getattr(self, "_out_pause", None) is not None:
                    tt = self.drone.telemetry()          # (restart the ride where we are)
                    rider = Rider(sc, self.line, "out", now, tt.x, tt.y, x_lane + side, delay, tt.vx, tt.vy,
                                  lock_dx=lock_dx)
                    self.rider = rider
                    self._out_pause = None
                    self.extra["home_yield"] = None
            tx, ty2, tvx, tvy = rider.target() if rider.done else (rider.x, rider.y, rider.vx, rider.vy)
            vz = 0.0
            if rider.done and now >= down_t:
                if self.state == "waiting_45":
                    self.set_state("descending_in")
                z = max(plan.alt, z - sc.descent * dt)
                vz = -sc.descent if z > plan.alt else 0.0
            self.send_checked(tx, ty2, z, velocity=(tvx, tvy, vz))
            if self.state == "descending_in" and z <= plan.alt and abs(self.drone.telemetry().z - plan.alt) < 1.0:
                self.set_state("in_place")
                return "in_place"
            self._sleep_tick(rate)
        return "recalled"

    def _recall_ride_home(self, z):
        """T9-122 (plain bug, dry batch b010 s3-s6): the RECALL came while we were still riding
        out on the scaled line, far from our worker. Hovering there ("waiting_home") left us out of
        every drone's radio range once the line stopped at its turn (b010 s3: spare 14 at (138, 99),
        ~400 m from the chain): the GCS's GO HOME never reached us and the landing trickle, which
        waits for each drone to leave, stalled for the rest of the run. Instead ride the HOME
        reference (the relieved drones' scaled-line ride) at our own height to the corridor exit,
        near the GCS end of the chain, and wait there. The safety hold guards every step."""
        sc = self.sc
        rate = self.drone.motion.rate_hz
        t = self.drone.telemetry()
        now = self.clock()
        if sc.recall_home_all_phases and t.x < sc.west_x - 9.0:
            # T9-125 (b012 s9): recalled just past the corridor exit, west of where the rider can
            # lock onto the scaled line - the reference never locked and swung north-south with
            # the line for 35 min. Here we are already at the GCS end of the chain: wait here.
            self.log.event(now, "recall_ride_home", node=self.name, x=round(t.x, 1), y=round(t.y, 1),
                           skipped="at_corridor_exit")
            return
        # T9-125 (b012 s9 and s8): the line has STOPPED at its turn, so the home reference must not
        # follow where the line would have been (the run's Line goes on for 4,000 s: the reference
        # swung +-160 m north-south). It keeps our own north-south position: straight west to the
        # west zone's edge, then into the +-home_exit_y band, then the corridor exit.
        line = _FrozenLine(t.y, sc.c) if sc.recall_home_all_phases else self.line
        rider = Rider(sc, line, "home", now, t.x, t.y, sc.west_x, vx=t.vx, vy=t.vy)
        self.rider = rider
        self.log.event(now, "recall_ride_home", node=self.name, x=round(t.x, 1), y=round(t.y, 1))
        paused = None
        while not self.stop_event.is_set() and not rider.done:
            self.poll()
            now = self.clock()
            if getattr(sc, "end_d63", False):
                # D63 (e004 s3: three drones relieved at the end met at the corridor mouth at 74 m and
                # held for each other): the in-mission home queue (T9-33) - wait behind a drone going
                # home that is nearer the exit; only the one behind waits, so two never wait for each other
                ahead = self.home_queue_ahead(now, paused=paused is not None)
                if ahead is not None:
                    if paused is None:
                        tt = self.drone.telemetry()
                        rs = max(1e-6, math.hypot(tt.vx, tt.vy))
                        paused = (tt.x, tt.y, (tt.vx / rs, tt.vy / rs) if rs > 0.5 else None)
                        self.log.event(now, "home_queue", node=self.name, behind=ahead)
                    self.extra["home_yield"] = ahead
                    hx, hy = self.hold_point(paused[0], paused[1], paused[2])
                    paused = (hx, hy, paused[2])
                    self.send_checked(hx, hy, z, velocity=(0.0, 0.0, 0.0))
                    self._sleep_tick(rate)
                    continue
                if paused is not None:                # (restart the ride where we are)
                    self.extra["home_yield"] = None
                    tt = self.drone.telemetry()
                    rider = Rider(sc, line, "home", now, tt.x, tt.y, sc.west_x, vx=tt.vx, vy=tt.vy)
                    self.rider = rider
                    paused = None
            while rider.t < now - 1e-6 and not rider.done:
                rider.step(min(0.1, now - rider.t))
            self.send_checked(rider.x, rider.y, z, velocity=(rider.vx, rider.vy, 0.0))
            self._sleep_tick(rate)
        t = self.drone.telemetry()
        self.log.event(self.clock(), "recall_ride_home_end", node=self.name, x=round(t.x, 1), y=round(t.y, 1))

    def _recall_climb_home(self):
        """T9-128 (plain bug, dry batch b014 s3/s9/s11): the RECALL came while we were beside our
        worker (in place at 20 m, or coming down to it) and our HANDOVER had not come. The worker
        then flew on with the line to its stop at the turn (up to ~340 m away) while we hovered
        where we were, out of everyone's radio range (s3: spare 2 at (50, 110), the line at
        y = -229): the GCS's GO HOME never reached us and the landing trickle stalled. Now we
        climb back to the ride-out height where we are and ride home to the corridor exit like
        a spare recalled on its ride out (T9-122/T9-125). The safety hold guards every step."""
        z = self.plan.out_alt
        t = self.drone.telemetry()
        self.log.event(self.clock(), "recall_climb_home", node=self.name, state=self.state,
                       x=round(t.x, 1), y=round(t.y, 1), z=round(t.z, 1))
        if t.z < z - 0.5:
            self.vertical(z, self.mcfg["climb_mps"])
        self._recall_ride_home(z)

    def _recall_to_lane(self, x, z):
        """T9-129 (plain bug, dry batch b014 s1/s3/s10/s12): an early handover (the tired drone's
        battery deadline) sent the lane's drone home while we were still riding out; then the
        RECALL came and we rode home too. The lane stayed empty and the stopped line had a 111 m
        hole: everyone east of it was out of radio range of the GCS, the GCS never heard them
        reach "waiting_home" and the landing trickle never began. The lane is ours: fly to its
        place at the line's stop (our ride height), go down to the sweep height and wait there
        for GO HOME like the rest of the line."""
        ys = self.y_stop()
        self.log.event(self.clock(), "recall_to_lane", node=self.name, x=round(x, 1), y=round(ys, 1))
        self.step(self.gov.finish())
        self.fly_path([(x, ys)], z)
        self.vertical(self.plan.alt, self.mcfg["climb_mps"])
        self.set_state("waiting_home")

    def _surveyor_wait_takeover(self, job):
        """In place at 20 m beside the worker, flying its schedule, until the HANDOVER."""
        rate = self.drone.motion.rate_hz
        rider = self.rider
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            if self.took_over is not None:
                return "took_over"
            grace = getattr(self.sc, "end_finish_self_back_s", None)
            if getattr(self, "_end_hold", None) is not None and grace is not None and self.stop_after is not None \
                    and self.end_cmd.get(job["num"]) != "back" \
                    and now - float(self.stop_after) > self.sc.end_finish_timeout_s + float(grace):
                # T9-187 (a deadlock; b029 s1/s2/s3/s12): the GCS gives a finish up after its time limit
                # and sends "back" - which a spare out of its radio range never hears. s2: spare 2 took
                # off 1.6 s before the RECALL, was told to finish lane 7 at the far end, lost the GCS on
                # the way, reached its place at 2,059 s and waited there until the lab's end (2,040 s).
                # Past the GCS's own limit + this grace, with no HANDOVER, we take it as "back".
                self.end_cmd[job["num"]] = "back"
                self.log.event(now, "end_finish_self_back", node=self.name, num=job["num"])
            if getattr(self, "_end_hold", None) is not None and self.end_cmd.get(job["num"]) == "back":
                self._end_hold = None
                return self._end_finish_undone(job, self.plan.out_alt)   # (the GCS gave the finish up)
            if getattr(self, "_end_hold", None) is not None:
                # D63 "finish": beside the stopped worker until the GCS hands its place over
                self.send_checked(self._end_hold[0], self._end_hold[1], self.plan.alt, velocity=(0.0, 0.0, 0.0))
                self._sleep_tick(rate)
                continue
            if (self.stop_after is not None or self.mission_over) and self._end_branch(job) == "finish":
                self._end_finish_out(job)                  # (D63: follow the worker to its stop)
                continue
            if self.stop_after is not None or self.mission_over:
                if self.sc.recall_home_beside:
                    self._recall_climb_home()                # (T9-128)
                self.step(self.gov.finish())
                self.set_state("waiting_home")
                return "recalled"
            while rider.t < now - 1e-6:
                rider.step(min(0.1, now - rider.t))
            tx, ty, tvx, tvy = rider.target()
            self.send_checked(tx, ty, self.plan.alt, velocity=(tvx, tvy, 0.0))
            self._sleep_tick(rate)
        return "recalled"

    # ----- T9 Rev 2: the relay handover BESIDE (no 5th relay) ----------------------------------------
    def out_depart_t(self, job, ty):
        """T9-88: the PLAN's time (our clock) at which this job's spare starts its gate leg: the
        planned launch + take-off overhead + the climb to out_alt + the short leg from the pad
        to the track (swap_plan.py's t_top + T1), or None (no launch time in the job)."""
        lt = (job or {}).get("launch_t")
        if lt is None:
            return None
        sc = self.sc
        return float(lt) + sc.overhead + sc.out_alt / sc.climb + \
            start_stop_time(abs(ty - self.pad[1]), sc.v, sc.start_a, sc.a)

    def fly_job_out(self, ty, x_end):
        """A job's way out at out_alt from the top of the climb: over the pad -> the track y ->
        x_end. T9-88 (dry batch b007): the run left the top ~5 s later than the plan (the climb's
        overshoot settle and a creeping 3 m rest-to-rest leg to the track), and a spare whose
        take-off had waited a few seconds flew the whole way out 60-100 m behind its planned
        place and met the climbing old relay 3. Now: hover at the top until the planned start of
        the gate leg (never earlier than the plan), then pad -> track -> x_end as ONE smoothed
        route (no stop at the track)."""
        plan, sc = self.plan, self.sc
        ga = self.mcfg.get("start_accel_mps2")
        if not sc.out_on_plan:
            self.fly_leg(self.pad[0], ty, plan.out_alt, start_accel=ga)
            self.fly_leg(x_end, ty, plan.out_alt, start_accel=ga)
            return
        dep = self.out_depart_t(self.job, ty)
        if dep is not None and self.clock() < dep:
            rate = self.drone.motion.rate_hz
            t = self.drone.telemetry()
            hx, hy = t.x, t.y
            self.log.event(self.clock(), "out_on_plan_wait", node=self.name, wait_s=round(dep - self.clock(), 2))
            while not self.stop_event.is_set() and self.clock() < dep:
                self.poll()
                self.send_checked(hx, hy, plan.out_alt, velocity=(0.0, 0.0, 0.0))
                self._sleep_tick(rate)
        elif dep is not None:
            self.log.event(self.clock(), "out_on_plan_late", node=self.name, late_s=round(self.clock() - dep, 2))
        if getattr(sc, "recall_no_late_launch", True):
            # T9-131 (plain bug, b015 s3/s10/s11): the RECALL came while we flew out along the
            # corridor; we flew on to the exit, where spares recalled earlier wait for GO HOME,
            # and our safety hold kept us 25 m behind one of them for the rest of the run. We
            # were never "waiting_home", so the GCS's landing trickle (it starts once everyone
            # airborne waits) never began. Now the leg stops where we are at the RECALL; the
            # caller then waits for GO HOME there (in the GCS's radio range).
            self.path_abort = self._recalled
        try:
            self.fly_path([(self.pad[0], ty), (x_end, ty)], plan.out_alt, start_accel=ga)
        finally:
            self.path_abort = None
        if self._recalled():
            self.log.event(self.clock(), "job_out_recalled", node=self.name)

    def slide_may_start(self, e, frm, now, t_h, fallback):
        """Beside handover: may we slide into the place now? e = the old relay's table entry.
        Yes when it is gone (not in the table / lost), above relay_slide_after_z_m, or - after
        `fallback` s - (T9-90) no longer heard. T9-90 (b008, 10 of 16 runs): the plain time-out
        slid the spare into the place while the old relay (held in its climb wait) was still at
        20 m there; while the old relay is heard and low we keep working from beside."""
        sc = self.sc
        if e is None or frm in self.lost or e.z >= sc.relay_slide_z:
            return True
        if getattr(sc, "slide_old_landed", False) and e.z <= self.fcfg["airborne_above_m"]:
            # T9-189 (a deadlock; b030 s10): the old relay went home in the end's first wave and LANDED
            # (heard at 0.2 m); "heard and low" read as still in the chain, and spare 5 waited beside
            # relay place 0 for 2,494 s, until the lab's end. On the ground it is gone.
            return True
        if now - t_h < fallback:
            return False
        return (not sc.slide_wait_heard) or now - e.recv_t > sc.slide_unheard_s

    def relay_lag(self, now, ref):
        """T9-87: (dx, dy) = relay `ref`'s heard position minus our computed place (its lag behind
        the place it flies), or None when it is not heard on the chain."""
        if not ref or ref == self.name or ref in self.lost:
            return None
        est = self.others(now, True).get(ref)
        e = self.table.get(ref)
        if est is None or e is None or e.state not in SWAP_CHAIN_STATES:
            return None
        (x, y, _z), _v, _r, _n = self.relay_target(now, exact=True)
        return est[0] - x, est[1] - y

    def relay_side_point(self, now, sign, ref=None, deg=0.0, anchor=None):
        """(x, y, vx, vy): relay_side_m to one side of our place as relay `index` (the planner's
        relay_side_xy): across the chain, normal to the line from the previous relay (or the GCS)
        to the next one (or the line's west end).
        anchor (T9-87): (dx, dy) - beside our computed place moved by this fixed offset (the old
        relay's lag frozen at the handover) instead of beside the old relay's heard position."""
        (x, y, _z), (vx, vy), rank, n = self.relay_target(now, exact=True)
        # T9-63 (smoke run 1, 509.8 s, 20.0 m): beside the relay's HEARD position (its heartbeat,
        # dead-reckoned - what our radio told us), not beside where it should be: the relay flies
        # its own smoothed place with a lag, and a side point taken from the computed place was
        # only 20-25 m from the real relay. The computed place is the fallback (relay not heard).
        # T9-87 (dry batch b007, 11 of 16 runs, 19.6-19.98 m to surveyor 0 at ~685 s): AFTER the
        # handover the old relay climbs out and may brake in a safety hold; a side point taken
        # from its heard position then stopped too, the spare braked from 9 to 3 m/s beside the
        # moving line and the lane-0 surveyor behind it closed in. After the handover the spare
        # therefore keeps moving with the chain's computed place (+ the lag frozen at the
        # handover, so there is no jump) - as the planner models it (relay_side_xy).
        if anchor is not None:
            x, y = x + anchor[0], y + anchor[1]
        elif ref and ref != self.name and ref not in self.lost:
            est = self.others(now, True).get(ref)
            e = self.table.get(ref)
            if est is not None and e is not None and e.state in SWAP_CHAIN_STATES:
                x, y, vx, vy = est[0], est[1], est[3], est[4]
        geo = self.plan.relay_geo
        end = self.line_end(now)
        prev = geo.point(end, rank - 1, n)[:2] if rank > 0 else tuple(self.plan.gcs_xyz[:2])
        nxt = geo.point(end, rank + 1, n)[:2] if rank + 1 < n else end
        dx, dy = nxt[0] - prev[0], nxt[1] - prev[1]
        L = math.hypot(dx, dy) or 1.0
        # (T9-73: deg > 0 = turned toward the next relay, as the planner's relay_side_xy)
        ox, oy = side_offset_vec((dx / L, dy / L), sign, self.sc.relay_side_m, deg)
        return x + ox, y + oy, vx, vy

    def _relay_beside_job(self, job, pos):
        """A relay job, beside handover (T9 Rev 2, Review 2 item 1): out at 45 m to the gate, to
        above our side point (relay_side_m across the chain from relay `pos`'s place), down to
        20 m there at the planned down time ("in_place": we relay from there - the chain stays at
        4, we are not on the roster yet), take the duty at the HANDOVER (the GCS puts us on the
        roster as relay `pos` at once), wait until the old relay has climbed above
        relay_slide_after_z_m, slide into the place, then work as relay `pos`."""
        sc, plan, m = self.sc, self.plan, self.mcfg
        rate = self.drone.motion.rate_hz
        ga = m.get("start_accel_mps2")
        sign = 1.0 if float(job.get("side_m", 0.0)) >= 0 else -1.0
        deg = float(job.get("side_deg", 0.0) or 0.0)             # T9-73
        if not job.get("t0_final"):
            # T9-64 (smoke run 2, 527 s, 19.98 m): until the GCS has chosen START, the line is at
            # rest for us (as for the formation's relays). With the GCS's ESTIMATED START our
            # picture of the chain was bent while the real line still stood at y = 0: the side
            # direction and the slide target were ~15 m off, toward the next relay.
            self.t0 = None
        self.set_role("relay", pos)
        if self.take_off() == "grounded":
            return self._grounded()                     # (T9-131)
        self.set_state("job_out")
        ty = track_y(self.pad, plan.track_m)
        self.fly_job_out(ty, plan.gate_x)                          # (T9-88)
        self.set_state("outbound")
        z = plan.out_alt
        down_t = float(job.get("down_t") or 0.0)
        t_log = -1e9
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            if self.stop_after is not None and self.took_over is None:
                # the mission ended before our handover: home with the others (trickle)
                self.step(self.gov.finish())
                self.log.event(now, "replacement_abandoned", node=self.name, key=pos)
                self.set_state("waiting_home")
                return "recalled"
            ref = (self.took_over or {}).get("frm") or self.relay_names.get(pos)
            sx, sy, vx, vy = self.relay_side_point(now, sign, ref, deg)
            tt = self.drone.telemetry()
            off = math.hypot(tt.x - sx, tt.y - sy)
            if self.state == "outbound":
                if now - t_log >= 5.0:
                    t_log = now
                    self.log.event(now, "side_wait", node=self.name, key=pos, off_m=round(off, 1),
                                   down_in_s=round(down_t - now, 1))
                if off < 5.0 and (now >= down_t - 0.5 or self.took_over is not None):
                    self.set_state("descending_in")
                elif self.relay_spare_queued(now):
                    # T9-47: queue like a rider at 45 m (a frozen hold point)
                    if getattr(self, "_rq_pause", None) is None:
                        spd = max(1e-6, math.hypot(tt.vx, tt.vy))
                        self._rq_pause = (tt.x, tt.y, (tt.vx / spd, tt.vy / spd) if spd > 1.0 else None)
                        self.log.event(now, "out_queue", node=self.name, relay_spare=True)
                    hx, hy = self.hold_point(self._rq_pause[0], self._rq_pause[1], self._rq_pause[2])
                    self._rq_pause = (hx, hy, self._rq_pause[2])       # (Review 2: never back)
                    self.send_checked(hx, hy, z, velocity=(0.0, 0.0, 0.0))
                    self._sleep_tick(rate)
                    continue
                elif plan.fence.segment_inside((tt.x, tt.y), (sx, sy), 3.0):
                    self.send_checked(sx, sy, z, velocity=(vx, vy, 0.0))     # straight there (T9-32)
                    self._sleep_tick(rate)
                    continue
                else:
                    # round the fence corner: along the chain path to our place (T7r2's lead point)
                    (lx, ly, _lz), (lvx, lvy), _r, _n = self.relay_target(now)
                    self.send_checked(lx, ly, z, velocity=(lvx, lvy, 0.0))
                    self._sleep_tick(rate)
                    continue
            # descending_in / in_place: on the side point, down to 20 m
            if z > plan.alt:
                z = max(plan.alt, z - m["descent_mps"] / rate)
            self.send_checked(sx, sy, z, velocity=(vx, vy, -m["descent_mps"] if z > plan.alt else 0.0))
            if self.state == "descending_in" and z <= plan.alt and abs(tt.z - plan.alt) < 1.0:
                self.set_state("in_place")
                self.log.event(now, "relay_side_in_place", node=self.name, key=pos, off_m=round(off, 1))
            if self.took_over is not None and self.state == "in_place":
                break
            self._sleep_tick(rate)
        if self.stop_event.is_set():
            return "recalled"
        # the duty is ours (the roster has us as relay `pos`); the old relay climbs straight up
        frm = (self.took_over or {}).get("frm")
        t_h = self.clock()
        # T9-87: from the handover on, beside the computed place + the old relay's lag now
        anchor = self.relay_lag(t_h, frm) if sc.slide_anchor else None
        if sc.slide_anchor and anchor is None:
            anchor = (0.0, 0.0)
        fallback = (sc.relay_slide_z - plan.alt) / sc.climb + 15.0
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            e = self.table.get(frm) if frm else None
            if self.slide_may_start(e, frm, now, t_h, fallback):
                break
            sx, sy, vx, vy = self.relay_side_point(now, sign, frm, deg, anchor)
            self.send_checked(sx, sy, plan.alt, velocity=(vx, vy, 0.0))
            self._sleep_tick(rate)
        t_s = self.clock()
        self.log.event(t_s, "relay_slide", node=self.name, key=pos, waited_s=round(t_s - t_h, 2),
                       old_z=round(e.z, 1) if e is not None else None)
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            f = min(1.0, start_stop_distance(now - t_s, sc.relay_side_m, sc.slide_v, sc.slide_a, sc.slide_a)
                    / sc.relay_side_m)
            sx, sy, vx, vy = self.relay_side_point(now, sign, frm, deg, anchor)
            (px, py, _pz), (pvx, pvy), _r, _n = self.relay_target(now, exact=True)
            self.send_checked((1 - f) * sx + f * px, (1 - f) * sy + f * py, plan.alt,
                              velocity=((1 - f) * vx + f * pvx, (1 - f) * vy + f * pvy, 0.0))
            if f >= 1.0:
                break
            self._sleep_tick(rate)
        self.log.event(self.clock(), "relay_joined", node=self.name, key=pos, beside=True)
        return self.relay_work()

    def _relay_wait_takeover(self):
        """Joined as relay key + 0.5 (the chain re-spaced for 5): hold our place until the HANDOVER."""
        rate = self.drone.motion.rate_hz
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            if self.took_over is not None:
                return "took_over"
            if self.stop_after is not None:
                return self.relay_work()
            if not self.five_fit(now, self.handover_fit_s(now)):
                # decision T9-18: we are the 5th relay and 5 will not fit for the rest of the
                # handover: back off (the old relay keeps the place) and try the next window
                self.log.event(now, "join_backoff", node=self.name, key=self.index, z=round(self.drone.telemetry().z, 1))
                return "backoff"
            (x, y, z), (vx, vy), _r, n = self.relay_target(now)
            self.extra["chain_n"] = n
            self.send_checked(x, y, z, velocity=(vx, vy, 0.0))
            self._sleep_tick(rate)
        return "recalled"

    # ----- the pads -------------------------------------------------------------------------------
    def column_conflict(self, xy, z_of_t, horizon_s, vel=None, skip=()):
        """Decision T9-31: would our vertical move over xy (z_of_t(t) = our height t s from now;
        <= airborne_above_m: on the ground) come within R_SAFE + sep_margin_m of another drone
        moving on at its heard velocity (extrapolated for at most column_predict_s, then
        held)? The same rule as the planner's (R_SAFE + margin between every pair at every
        moment). Returns the other drone's name, or None.
        vel (T9-89): our own (vx, vy) - we move on from xy at this velocity while we climb (a
        relieved relay climbs following its moving place, T9-74); None = straight up over xy."""
        sc, air = self.sc, self.fcfg["airborne_above_m"]
        lim = sc.r_safe + sc.margin_m
        cx = getattr(sc, "column_limit_extra_m", None)
        if cx is not None:
            # T9-140: the plan's own pad geometry - the REAL R_SAFE (sc.r_safe carries the run-time
            # buffer) + column_limit_extra_m, kept below pad_sep_m so drones straight over pads the
            # plan uses together never hold each other
            lim = sc.r_safe - getattr(sc, "runtime_buffer_m", 0.0) + cx
        others = self.others(self.clock(), True)
        k = int(horizon_s) + 1
        # T9-121 (plain bug, dry batch b010: 6 of 10 runs gridlocked): a drone ALREADY within the
        # limit that our move never brings closer than it is now is no reason to wait - waiting
        # cannot change that distance. Two landers hovering at 74 m over pads 24.7 m apart (the
        # plan allows 24 m; the agents check R_SAFE + 1 m buffer + 4 m = 25 m) each waited for the
        # other for the rest of the run (b010 s1: drones 13 and 7 from ~1,200 s to the end), and
        # the whole landing queue behind them stalled. With no_closer_eps_m <= 0 the old rule.
        eps = float(getattr(sc, "column_no_closer_eps_m", 0.5))
        for n, (x, y, z, vx, vy, vz) in others.items():
            if n == GCS or n in skip:             # (skip: T9-107, a relieved relay's own replacement)
                continue
            d0 = None
            for i in range(k + 1):
                t = horizon_s * i / k
                zm = z_of_t(t)
                tp = min(t, sc.column_predict_s)
                zo = max(0.0, z + vz * tp)
                mx, my = (xy[0] + vel[0] * t, xy[1] + vel[1] * t) if vel is not None else xy
                d = math.dist((mx, my, zm), (x + vx * tp, y + vy * tp, zo))
                if d0 is None:
                    d0 = d
                if zm <= air or zo <= air:
                    continue
                if d < lim and (eps <= 0.0 or d < d0 - eps):
                    return n
        return None

    def pad_low_busy(self, pad, states, above_m=0.0):
        """Review 1 item 1 at run time (decision T9-34): a drone in one of `states` over a pad
        closer than pad_sep_m to `pad` that is LOW - airborne below low_z (R_SAFE + 1 m), or (a
        take-off) still on its pad - occupies the pads near it. A lander HOVERING at low_z is not
        below it, so a lander and a take-off can never wait for each other. Dry run 15: a spare
        took off while a relieved relay was below 21 m over a pad 21.6 m away (a pad clash)."""
        now, low = self.clock(), self.sc.low_z - 0.5 + above_m
        for n in self.table.names():
            if n in (self.name, GCS) or n in self.lost:
                continue
            e = self.table.get(n)
            p2 = (e.extra or {}).get("pad") if e is not None else None
            if p2 is None or now - e.recv_t > 3.0 or e.state not in states:
                continue
            if can_pair(tuple(p2), tuple(pad), self.plan.pad_sep_m):
                continue
            if e.z < low:
                return n
        return None

    def take_off(self):
        """T7r2's take-off (column check), after decision T9-31: a spare (JOB) first waits while
        its climb from its pad to 45 m would come within R_SAFE + margin of another drone's
        predicted motion. (T9-30's state rule - wait while a pad < 24 m away has a landing or
        take-off - made spares wait for drones far above them and cascaded into missed relay
        windows: dry run 12.)"""
        if self.job is not None:
            sc = self.sc
            T = sc.overhead + sc.out_alt / sc.climb
            prof = lambda t: max(0.0, min(sc.out_alt, (t - sc.overhead) * sc.climb))
            t_w, logged = self.clock(), None
            # T9-177 (plain bug, b025: 79 of 80 take-off HOLDs came too late): the GCS's planner sees a
            # spare only once its JOB is out, so its HOLD arrives ~0.5-1 s AFTER the JOB - after this gate
            # had already let us go. We listen hold_listen_s after the JOB (overlapping the claim's own
            # wait below) and look at the HOLD again once the claim is ours.
            t_listen = self.clock() + self.hold_listen_s
            while True:
                while not self.stop_event.is_set():
                    self.poll()
                    if getattr(sc, "recall_no_late_launch", True) and (self.stop_after is not None or self.mission_over):
                        # T9-131 (plain bug, b015 s11): the RECALL came while we waited to lift off;
                        # we stay on our pad ("grounded": fly_job ends the job, we never take off)
                        self.log.event(self.clock(), "takeoff_cancelled", node=self.name, why="recall")
                        return "grounded"
                    busy = self.gcs_held("takeoff") or self.column_conflict(self.pad, prof, T) or \
                        self.pad_low_busy(self.pad, ("landing",), above_m=10.0)
                    if busy is None:
                        break
                    if logged is None:
                        logged = busy
                        self.log.event(self.clock(), "takeoff_wait", node=self.name, other=busy)
                    self.wait_tick()
                self.extra["pad"] = list(self.pad)       # (the pad we lift from, for the others' pad rule)
                if not self.claim_takeoff():
                    return SortieSurveyor.take_off(self)   # (stopping: let T7r2's code handle it)
                while not self.stop_event.is_set() and self.clock() < t_listen and self.gcs_held("takeoff") is None:
                    self.poll()                          # (the rest of the listening time, claim held)
                    self.wait_tick()
                if self.gcs_held("takeoff") is None or self.stop_event.is_set():
                    break
                self.extra["claim"] = None               # (a HOLD came: give the claim back, wait at the gate)
                if logged is None:
                    logged = "GCS"
                    self.log.event(self.clock(), "takeoff_wait", node=self.name, other="GCS")
            if logged is not None:
                self.log.event(self.clock(), "takeoff_wait_end", node=self.name, waited_s=round(self.clock() - t_w, 2))
        try:
            return self._guarded_takeoff()
        finally:
            self.extra["claim"] = None

    def _guarded_takeoff(self):
        """T7r2's take-off (column clear, then up), but - decision T9-55 - the autopilot's own
        take-off command goes only to takeoff_guard_z_m; the climb on to out_alt is ours
        (vertical(), through the governor) WITH the safety hold on. T7r2's take-off climbs
        blind once started: dry run 48 (schedule 171, 841 s, 19.98 m) a spare took off while
        another came over its column at 45 m and climbed into it. A drone still climbing
        yields in a mutual hold (yield_priority), so the one above flies on."""
        d, plan = self.drone, self.plan
        px, py = self.pad
        logged = False
        while True:                               # take-off column clear (vertical, over our pad)
            c = next((c for c in (self.conflict((px, py, h), quiet=True) for h in (5.0, 15.0, 25.0, plan.out_alt))
                      if c), None)
            if not c:
                break
            if not logged:
                self.holds += 1
                self.log.event(self.clock(), "safety_hold", node=self.name, other=c[0], distance_m=round(c[1], 2),
                               limit_m=c[2], state="before_takeoff")
                logged = True
            self.wait_tick()
        self.set_state("taking_off", sortie=self.k, pad=list(self.pad))
        self.step(d.set_guided())
        self.step(d.arm())
        self.log.event(self.clock(), "takeoff", node=self.name, gps_node=self.name, sortie=self.k, pad=list(self.pad),
                       pack=self.packs[-1])
        self.step(d.takeoff(min(self.sc.takeoff_guard_z_m, plan.out_alt)))
        self.vertical(plan.out_alt, self.mcfg["climb_mps"])
        self.step(d.point_camera_down())

    def _takeoff_rival(self, mine, pad=None):
        """A drone on a pad closer than pad_sep_m to `pad` (ours) that is taking off (still
        climbing out), coming down onto it, or claims a pad operation before us (same moment:
        the smaller name first) - T9-44."""
        now = self.clock()
        pad = tuple(pad if pad is not None else self.pad)
        air = self.fcfg["airborne_above_m"]
        for n in self.table.names():
            if n in (self.name, GCS) or n in self.lost:
                continue
            e = self.table.get(n)
            p2 = (e.extra or {}).get("pad") if e is not None else None
            if p2 is None or now - e.recv_t > 3.0:
                continue
            if can_pair(tuple(p2), pad, self.plan.pad_sep_m):
                continue
            if (e.state == "taking_off" and e.z < self.sc.out_alt - 1.0) or (e.state == "landing" and e.z > air):
                return n
            c = (e.extra or {}).get("claim")
            if c is not None and mine is not None and (c < mine - 1e-6 or (abs(c - mine) <= 1e-6 and n < self.name)):
                return n
        return None

    def claim_takeoff(self, pad=None):
        """Decision T9-44: two take-offs from pads < 24 m apart must never overlap (D51; the
        planner never plans it, but delays can slide one onto another). We claim the take-off in
        our heartbeat, wait takeoff_claim_s (longer than a heartbeat takes to arrive), and go only
        if no drone on a pad < 24 m away is taking off or claimed before us; else we withdraw and
        try again. Dry run 25 (1011 s, 12.08 m): two spares took off 0.6 s apart from pads 12 m
        apart - neither could see the other on the ground. Returns False when stopping.
        T9-154 (plain bug, b018 s7): a caller that is IN THE AIR (a lander claiming its pad's
        neighbourhood from the approach height) sets self.claim_hold = (x, y, z) first: that point
        is sent on every tick of the wait. Before, nothing was sent while a lander waited here; drone 2 waited 63 s
        for a rival's take-off (1,525-1,589 s) on its last target, slid 30 m west from over its pad
        and left the geofence by 6 m, which stopped the run."""
        hold = getattr(self, "claim_hold", None)

        def tick():
            if hold is None:
                return self.wait_tick()                      # (on the ground: nothing to fly)
            self.poll()
            self.send_checked(hold[0], hold[1], hold[2], velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(self.drone.motion.rate_hz)

        logged = False
        while not self.stop_event.is_set():
            self.poll()
            if self._takeoff_rival(None, pad) is None:
                mine = self.clock()
                self.extra["claim"] = mine
                t_end = mine + self.sc.takeoff_claim_s
                while not self.stop_event.is_set() and self.clock() < t_end:
                    self.poll()
                    tick()
                rival = self._takeoff_rival(mine, pad)
                if rival is None:
                    return True
                self.extra["claim"] = None
                if not logged:
                    self.log.event(self.clock(), "takeoff_claim_lost", node=self.name, other=rival)
                    logged = True
            tick()
        return False

    def pad_busy(self):
        """T7r2's rule (D51) for the trickle at the mission end. For a relieved drone landing
        during the mission (decision T9-31) the pads are judged by geometry instead: over our pad
        we wait while our descent would come within R_SAFE + margin of another drone's predicted
        motion (land_low_rule). The state rules tried first (T9-21, T9-29: wait at the gate while
        a pad < 24 m away is in use or a drone departs) delayed landings far beyond the plan
        and the delays cascaded (dry runs 11, 12)."""
        if getattr(self, "_landing_home", False):
            return None
        return SortieSurveyor.pad_busy(self)

    def descent_busy(self, z0):
        """T9-31: would our descent from z0 over our pad meet another drone's predicted motion?"""
        sc, m = self.sc, self.mcfg
        v = getattr(self.sc, "land_descent", m["recall_descent_mps"])     # (D67: faster while PACED)
        T = z0 / v + sc.land_s
        # T9-45: a drone still DEPARTING near our pad column (taking off, or on its first legs out
        # below 50 m within R_SAFE + 10 m) goes first - we wait at the approach height, 25 m
        # above the 45 m layer it leaves along. Dry run 28: a descent began just after a spare
        # 12 m away switched from taking off to its first leg out; each then held the other for
        # the rest of the run (16 at 65.7 m, 11 at 45 m) and the drones behind them queued.
        now = self.clock()
        occ = self.pad_occupant(self.home_pad)
        if occ is not None:
            return occ
        dep = self._departing_near(self.home_pad)
        if dep is not None:
            return dep
        return self.column_conflict(self.home_pad, lambda t: max(0.0, z0 - v * t), T)

    def _departing_near(self, pad):
        """T9-45: a drone still DEPARTING near the pad's column (taking off, or on its first legs
        out below 50 m within the column limit), or None."""
        sc, now = self.sc, self.clock()
        for n in self.table.names():
            if n in (self.name, GCS) or n in self.lost:
                continue
            e = self.table.get(n)
            if e is None or now - e.recv_t > 3.0 or e.state not in ("taking_off", "job_out", "outbound"):
                continue
            # (T9-83: within R_SAFE + the plan's margin, not a fixed R_SAFE + 10 m)
            # T9-141 (Review 9 item 5; b017: landers waited 107 s on average for take-offs, 24 of 56
            # waits from pads 24.7 m apart - the plan lets pads >= 24 m apart work together, but
            # depart_block_m carried the run-time buffer: 25 m): with column_limit_extra_m set, the
            # same distance as T9-140's column check - the REAL R_SAFE + column_limit_extra_m (23.5 m)
            blk = sc.depart_block_m
            cx = getattr(sc, "column_limit_extra_m", None)
            if cx is not None and getattr(sc, "depart_block_at_column_limit", True):
                blk = sc.r_safe - getattr(sc, "runtime_buffer_m", 0.0) + cx
            if e.z < 50.0 and math.hypot(e.x - pad[0], e.y - pad[1]) < blk:
                return n
        return None

    def pad_occupant(self, pad):
        """T9-117 (plain bug): the drone whose LAST report has it on `pad` (within pad_occupied_m of
        the centre and below low_z), or None. No age limit on the report: a drone on the ground
        stays there until it reports otherwise (a take-off is reported as it climbs). The descent
        checks above saw only airborne / departing drones, so a drone sitting on our pad for its
        battery swap was invisible: replay r002 b005_s7, 1,521-1,524 s, drone 22 came down on
        pad (-368, -9) onto drone 9 (swapping since 1,423 s; 1.83 m). The run was ~20 s off its
        plan (handover 14 late), so the plan's pad times no longer held."""
        if not self.sc.rule_pad_occupied:
            return None
        low = self.sc.low_z - 0.5
        for n in self.table.names():
            if n in (self.name, GCS) or n in self.lost:
                continue
            e = self.table.get(n)
            if e is None:
                continue
            if e.z < low and math.hypot(e.x - pad[0], e.y - pad[1]) < self.sc.pad_occupied_m:
                return n
        return None

    def land_low_rule(self, z_from):
        """Approach and land on our booked pad: down to low_z (R_SAFE + 1 m) over the pad, check
        the pads again there (T7r2's pad_busy; hover while a pad closer than pad_sep_m is in
        use), then the rest of the way down and LAND (decision T9-21)."""
        m, plan = self.mcfg, self.plan
        self.set_state("pad_approach")
        self.fly_path([tuple(self.home_pad)], z_from, tol=self.fcfg["land_align_tolerance_m"] + 0.7,
                      speed=getattr(self.sc, "queue_v", m["queue_speed_mps"]), accel=m["queue_accel_mps2"])   # (D67: PACED)
        # (T9-31: over our pad at the approach height, wait while our descent would come within
        # R_SAFE + margin of another drone's predicted motion)
        # T9-123 (plain bug, dry batch b011: 9 of 12 runs deadlocked at the pads): the descent check
        # and the pad claim below are repeated until the check still passes right AFTER the claim.
        # Before, a claim that had to wait for a neighbour's take-off (b011 s5, 1,586-1,615 s:
        # drone 2 over pad (-356, 9) waited for drone 1 climbing from (-368, 9), 12 m away) was
        # followed by the descent at once: the climber had just reached the top (47 m) and set off
        # along its way out, right under us. Each then held for the other for the rest of the run
        # (2 at 69 m, 1 at 47 m), the spares behind them queued, lanes went empty, the chain broke
        # and the trickle home never started.
        while True:
            t_w, logged = self.clock(), False
            while not self.stop_event.is_set():
                while not self.stop_event.is_set():
                    self.poll()
                    why = self.gcs_held("descent") or self.descent_busy(z_from)
                    if why is None:
                        break
                    if not logged:
                        self.log.event(self.clock(), "approach_wait", node=self.name, reason=why)
                        logged = True
                    self.send_checked(self.home_pad[0], self.home_pad[1], z_from, velocity=(0.0, 0.0, 0.0))
                    self._sleep_tick(self.drone.motion.rate_hz)
                # T9-44: claim the pad neighbourhood for our descent (a take-off and a descent on pads
                # < 24 m apart always come within R_SAFE + 3 m when they overlap; dry run 26: a descent
                # began 0.2 s before a take-off 12 m away)
                self.extra["pad"] = list(self.home_pad)
                self.claim_hold = (self.home_pad[0], self.home_pad[1], z_from)     # (T9-154: we are in the air)
                try:
                    self.claim_takeoff(self.home_pad)
                finally:
                    self.claim_hold = None
                if not self.sc.rule_recheck_after_claim:
                    break
                why = self.descent_busy(z_from)
                if why is None:
                    break
                self.extra["claim"] = None                  # (T9-123: withdraw, wait over the pad again)
                self.log.event(self.clock(), "descent_recheck_wait", node=self.name, reason=why)
                if not logged:
                    self.log.event(self.clock(), "approach_wait", node=self.name, reason=why)
                    logged = True
            if logged:
                self.log.event(self.clock(), "approach_wait_end", node=self.name, waited_s=round(self.clock() - t_w, 2))
            self.set_state("landing")
            self.extra["claim"] = None
            z_low = max(self.sc.low_z, plan.land_from_m)
            # T9-185 (a deadlock; b028 s4/s9, b029 s7): our descent began while a spare 27 m away was
            # still climbing; it then set off on its way out, 4 m toward our column, and stopped 22.5 m
            # from it (its follow rule: a drone near its path ahead). We held at 56 m above it - our hold
            # flickering on and off at its edge, so our yield's step up never went on - and neither moved
            # for 900 s. Now, while descending above descent_abort_min_z_m, a departing drone coming
            # within the T9-45 distance of our pad (the rule that keeps us at the approach height
            # before the descent) sends us back up to it, to wait there until it has left.
            abort = getattr(self.sc, "descent_abort_min_z_m", None)
            self.vertical_abort = (lambda: self.drone.telemetry().z > abort and
                                   self._departing_near(self.home_pad) is not None) if abort is not None else None
            self._vertical_aborted = False
            try:
                self.vertical(z_low, getattr(self.sc, "land_descent", m["recall_descent_mps"]),
                              accel=getattr(self.sc, "land_descent_a", m["recall_descent_accel_mps2"]))     # (D67: faster while PACED)
            finally:
                self.vertical_abort = None
            if not self._vertical_aborted:
                break
            self.log.event(self.clock(), "descent_abort", node=self.name, reason=self._departing_near(self.home_pad),
                           z=round(self.drone.telemetry().z, 1))
            self.set_state("pad_approach")
            self.vertical(z_from, self.sc.climb)                  # (back to the approach height)
        t_wait, free_since, logged = self.clock(), None, False
        hold = list(self.home_pad) + [self.drone.telemetry().z]
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            why = self.pad_low_busy(self.home_pad, ("taking_off",))     # (T9-34)
            if why is None:
                free_since = free_since if free_since is not None else now
                if now - free_since >= m.get("gate_free_s", 1.0):
                    break
            else:
                free_since = None
                if not logged:
                    self.log.event(now, "low_wait", node=self.name, reason=why, z=round(hold[2], 1))
                    logged = True
            self.send_checked(*hold, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(self.drone.motion.rate_hz)
        if logged:
            self.log.event(self.clock(), "low_wait_end", node=self.name, waited_s=round(self.clock() - t_wait, 2))
        self.vertical(plan.land_from_m, getattr(self.sc, "land_descent", m["recall_descent_mps"]),
                      accel=getattr(self.sc, "land_descent_a", m["recall_descent_accel_mps2"]))     # (D67: PACED)

    # ----- relieved: home ------------------------------------------------------------------------
    def go_home_relieved(self):
        """Give up the duty (HANDOVER) and fly home: climb to 70 m on our lane's schedule / our
        relay place, ride home on the scaled line, corridor to our pad gate, land on the booked pad."""
        sc, plan, m = self.sc, self.plan, self.mcfg
        h = self.handover
        self.relieved_count += 1
        self.home_rank = h["num"]
        self.extra["home_rank"] = h["num"]
        self.home_pad = tuple(h["land_pad"])
        self.extra["pad"] = list(self.home_pad)
        rate = self.drone.motion.rate_hz
        was_relay = self.role == "relay"
        if was_relay:
            # decision T9-41: before climbing out of the chain, check the whole climb (our place,
            # 20 -> 70 m) against the others' predicted motion; while a drone is about to pass
            # over us we keep our place as a relay (still counted) - at most climb_wait_s, and
            # never once 5 relays no longer fit (then we climb: T9-13). Dry run 22 (1350 s): a
            # relieved relay stopped at 51 m right under the 70 m home stream in the corridor; the
            # drone above could not pass over it and it could not climb past (19.97 m).
            sc0 = self.sc
            t_w, logged = self.clock(), None
            # T9-107 (shakedown 4, 740-760 s, then 17.6 m): relay 2's old relay waited 20 s for
            # its column to clear of its own replacement (beside it, still 6 m off its side point),
            # while the replacement waited for it to climb before sliding in (T9-90). Climbing
            # straight up only moves away from a drone at 20 m; the safety hold still guards it.
            skip = (h.get("to"),) if (sc0.relay_beside and sc0.climb_skip_replacement and h.get("to")) else ()
            while not self.stop_event.is_set() and self.clock() - t_w < sc0.climb_wait_s:
                self.poll()
                now = self.clock()
                t0z = self.drone.telemetry().z
                prof = lambda tt, z0=t0z: min(sc0.back_alt, z0 + sc0.climb * tt)
                (x, y, _z), (vx, vy), _r, _n = self.relay_target(now)
                # T9-89 (b008: 20 s climb waits under a spare riding out WITH the chain): with
                # relay_follow_climb our climb moves with the place - check the moving column
                busy = self.column_conflict((x, y), prof, (sc0.back_alt - t0z) / sc0.climb + 2.0,
                                            vel=(vx, vy) if sc0.follow_climb_check else None, skip=skip)
                if busy is None or (not sc0.relay_beside and not self.five_fit(now, sc0.leave_fit_s)):
                    break
                if logged is None:
                    logged = busy
                    self.log.event(now, "climb_wait", node=self.name, other=busy)
                self.send_checked(x, y, plan.alt, velocity=(vx, vy, 0.0))
                self._sleep_tick(rate)
            if logged is not None:
                self.log.event(self.clock(), "climb_wait_end", node=self.name, waited_s=round(self.clock() - t_w, 2))
        last = self.clock()
        t = self.drone.telemetry()
        z = t.z
        # 1. climb to the back layer while still flying the duty's motion
        self.set_state("leaving" if was_relay else "relieved")
        if self.detector is not None and not was_relay:
            self.detector.active = True                  # camera on while we are low (T9-6)
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            dt, last = max(0.0, now - last), now
            # T9-192: slow down before the top of the climb (the home layer is 6 m under the height limit)
            v_up = climb_top_speed(sc.climb, z, sc.back_alt, getattr(sc, "z_max", 80.0),
                                   getattr(sc, "climb_top_guard_m", None), getattr(sc, "climb_top_accel", None))
            z = min(sc.back_alt, z + v_up * dt)
            if was_relay:
                (x, y, _z), (vx, vy), _r, _n = self.relay_target(now)
                # the others stop counting us (5 -> 4) above leave_z - or AT ONCE when 5 relays no
                # longer fit (Review 1 item 2: dry run, a relay held at 31 m by a safety hold stayed
                # a 5th relay while the chain shortened and pushed the last relay to 19.6 m from
                # lane 0's surveyor)
                if self.state == "leaving":
                    high = self.drone.telemetry().z >= sc.leave_z
                    if high or (not sc.relay_beside and not self.five_fit(now, sc.leave_fit_s)):
                        self.set_state("relieved", reason="above leave height" if high else "5 no longer fit")
                        self._hold_xy = (self.drone.telemetry().x, self.drone.telemetry().y)
                if self.state == "relieved" and not (sc.relay_follow_climb and sc.relay_beside):
                    x, y = self._hold_xy                 # (T9-74 on: keep following the place to the top)
                    vx = vy = 0.0
            else:
                tau = now - self.t0
                rx, ry, rvx, rvy, *_ = self.route.ref(max(0.0, min(tau, self.route.duration)))
                rx += self._offset_now(now)              # (our lane after a close-up, item 3b)
                x, y, vx, vy = rx, ry, rvx, rvy
                if self.drone.telemetry().z > sc.safe_z and self.detector is not None:
                    self.detector.finish()
            self.send_checked(x, y, z, velocity=(vx, vy, v_up if z < sc.back_alt else 0.0))
            if z >= sc.back_alt and abs(self.drone.telemetry().z - sc.back_alt) < 1.5:
                break
            self._sleep_tick(rate)
        if was_relay and self.state == "leaving":
            self.set_state("relieved")
        # 2. home: a surveyor rides the scaled line to the corridor; a relay flies to the exit
        t = self.drone.telemetry()
        if not was_relay or t.x > self.sc.forest_x:                  # (T11: was -250, the 500 m world's edge)
            if not was_relay:
                yl, vyl = self.line.yv(self.clock())
                rider = Rider(sc, self.line, "home", self.clock(), t.x, t.y, sc.west_x, vx=t.vx, vy=t.vy)
                self.set_state("riding_home")
                paused = None
                while not self.stop_event.is_set() and not rider.done:
                    self.poll()
                    now = self.clock()
                    ahead = self.home_queue_ahead(now, paused=paused is not None)
                    if ahead is None:
                        # (T9-53: rides home follow the moving line, so "nearer the exit" is not
                        # always "in front" - dry run 46: the one nearer the exit flew TOWARD the
                        # waiting one. Also the direction-of-travel rule of the out-queue)
                        rs = math.hypot(rider.vx, rider.vy)
                        hd = paused[3] if paused is not None and len(paused) > 3 else \
                            ((rider.vx / rs, rider.vy / rs) if rs > 0.5 else None)
                        ahead = self.out_queue_ahead(now, heading=hd, anywhere=True)
                    if ahead is not None and paused is not None and now - paused[2] > 15.0:
                        e = self.table.get(ahead)
                        if e is not None and math.hypot(e.vx, e.vy) < 0.5:
                            ahead = None            # (it is not moving either: stop yielding, the holds decide)
                    if ahead is not None:
                        # decision T9-33: queue for the corridor mouth behind a drone going home
                        # that is nearer the exit than we are; we say so (T7r2 decision 89: it
                        # passes us with the yield margin)
                        if paused is None:
                            tt = self.drone.telemetry()
                            rs = max(1e-6, math.hypot(rider.vx, rider.vy))
                            paused = (tt.x, tt.y, now, (rider.vx / rs, rider.vy / rs))
                            self.log.event(now, "home_queue", node=self.name, behind=ahead)
                        self.extra["home_yield"] = ahead
                        hx, hy = self.hold_point(paused[0], paused[1], paused[3])
                        paused = (hx, hy, paused[2], paused[3])            # (Review 2: never back)
                        self.send_checked(paused[0], paused[1], sc.back_alt, velocity=(0.0, 0.0, 0.0))
                        self._sleep_tick(rate)
                        continue
                    if paused is not None:          # (the ride follows the moving line: restart it here)
                        self.extra["home_yield"] = None
                        tt = self.drone.telemetry()
                        rider = Rider(sc, self.line, "home", now, tt.x, tt.y, sc.west_x, vx=tt.vx, vy=tt.vy)
                        paused = None
                    while rider.t < now - 1e-6 and not rider.done:
                        rider.step(min(0.1, now - rider.t))
                    self.send_checked(rider.x, rider.y, sc.back_alt, velocity=(rider.vx, rider.vy, 0.0))
                    self._sleep_tick(rate)
                self.extra["home_yield"] = None
            else:
                self.set_state("home_corridor")
                # decision T9-22: via the forest side of the corridor mouth when we are off the
                # corridor's line (dry run 7: the straight line clipped the fence corner by 0.1 m)
                yc = max(-sc.home_exit_y, min(sc.home_exit_y, t.y))        # (Rev 2: fan out in the V)
                self.fly_path(([(sc.west_x, yc)] if abs(t.y) > sc.home_exit_y else []) + [(sc.exit_x, yc)], sc.back_alt,
                              start_accel=m.get("start_accel_mps2"))
        self._home_corridor_land(h)

    def _end_relieved_home(self):
        """D63 'finish' (the tired drone): our spare is beside us at the stopped line and the GCS
        handed our place over after the mission end. In-mission homing from a STOPPED line: climb
        straight up where we are to the back layer (the spare is side_m to our side, at 20 m),
        ride home on the frozen line to the corridor exit (T9-125's ride), then the corridor, our
        first-wave pad and the in-mission pad rules. The safety hold guards every step."""
        sc = self.sc
        h = self.handover
        self.relieved_count += 1
        self.home_pad = tuple(h["land_pad"])
        self.extra["pad"] = list(self.home_pad)
        t = self.drone.telemetry()
        self.log.event(self.clock(), "end_relieved_home", node=self.name, num=h["num"], x=round(t.x, 1),
                       y=round(t.y, 1), pad=list(self.home_pad))
        self.step(self.gov.finish())
        self.set_state("relieved")
        if self.detector is not None:
            self.detector.finish()
        self.vertical(sc.back_alt, sc.climb)
        self.set_state("riding_home")
        self._recall_ride_home(sc.back_alt)
        t = self.drone.telemetry()
        if t.x > sc.exit_x + 1.0:                       # (to the corridor exit at the back layer)
            yc = max(-sc.home_exit_y, min(sc.home_exit_y, t.y))
            self.set_state("home_corridor")
            self.fly_path([(sc.exit_x, yc)], sc.back_alt, start_accel=self.mcfg.get("start_accel_mps2"))
        self._home_corridor_land(h)

    def _end_wave_home(self):
        """D63 step 3: our GO HOME is the first wave's (a spare going back, a relay that cannot last):
        T9's in-mission homing, the same as the relieved drones of the wave fly (e003 s1: wave drones
        on T7r2's trickle routes and relieved ones on T9's corridor met near the pad gates and held
        for each other). Up to the back layer where we are; a surveyor-side drone rides home on the
        frozen line, a relay flies to the corridor; then the corridor, our wave pad, the pad rules."""
        sc = self.sc
        t = self.drone.telemetry()
        self.log.event(self.clock(), "end_wave_home", node=self.name, role=self.role, x=round(t.x, 1),
                       y=round(t.y, 1), z=round(t.z, 1), pad=list(self.home_pad))
        self.step(self.gov.finish())
        near = getattr(sc, "end_near_pad_m", None)
        if near is not None and t.z < sc.back_alt - 0.5 and \
                math.hypot(t.x - self.home_pad[0], t.y - self.home_pad[1]) <= near:
            # T9-174 (plain bug, a deadlock; b024 s1/s5/s6/s7/s8): LOW near the pads (a spare just
            # launched when the mission ended): straight to our wave pad at our height and the pad
            # rules there - no climb to the home layer, where the landers hover over the pads
            # next to ours waiting for us to clear (s1: 2,200 s, nobody landed after us)
            self.set_state("to_pad")
            self._landing_home = True
            try:
                self.land_low_rule(max(t.z, sc.low_z + 1.0))
            finally:
                self._landing_home = False
            return self._landed_home({"num": None})
        self.set_state("relieved")
        if t.z < sc.back_alt - 0.5:
            self.vertical(sc.back_alt, sc.climb)
        self.set_state("riding_home")
        if self.role == "relay":
            t = self.drone.telemetry()
            yc = max(-sc.home_exit_y, min(sc.home_exit_y, t.y))
            if t.x > sc.west_x:
                self.fly_path([(sc.west_x, yc)], sc.back_alt, start_accel=self.mcfg.get("start_accel_mps2"))
        else:
            self._recall_ride_home(sc.back_alt)
        t = self.drone.telemetry()
        if t.x > sc.exit_x + 1.0:
            yc = max(-sc.home_exit_y, min(sc.home_exit_y, t.y))
            self.set_state("home_corridor")
            self.fly_path([(sc.exit_x, yc)], sc.back_alt, start_accel=self.mcfg.get("start_accel_mps2"))
        self._home_corridor_land({"num": None})

    def _home_corridor_land(self, h):
        """The last part of the trip home of a relieved drone (in-mission homing): from the
        corridor exit to the gate of our booked pad, the pad rules, LAND (h = our HANDOVER)."""
        sc, plan, m = self.sc, self.plan, self.mcfg
        self.set_state("home_corridor")
        gate = (plan.gate_x, gate_y(self.home_pad, plan.track_m))
        self.fly_path([gate], sc.back_alt, start_accel=m.get("start_accel_mps2"))
        # 3. the gate and landing on the booked pad. Decision T9-21: at RUN TIME we keep T7r2's
        # conservative pad rule (wait at the gate, at 70 m and off every route, while a pad closer
        # than 24 m has a take-off or landing in progress) and check again at R_SAFE + 1 m over
        # the pad. The planner books pads with the low-only rule (Review 1 item 1), but a run
        # drifts from the plan: dry run 6, a relieved relay 50 s late came down at 58 m over a
        # spare climbing out from a pad 18 m away; both held for ever (deadlock).
        self._landing_home = True
        try:
            zg = self.wait_at_gate()
            self.land_low_rule(zg)
        finally:
            self._landing_home = False
        self._landed_home(h)

    def _landed_home(self, h):
        """Over our pad, low and cleared: the autopilot's LAND, then on the ground (h = our HANDOVER)."""
        self.step(self.drone.set_mode("LAND"))
        self.step(self.drone.wait_disarmed())
        self.pad = self.home_pad
        t = self.drone.telemetry()
        self.log.event(self.clock(), "landed", node=self.name, gps_node=self.name, sortie=self.k,
                       pad=list(self.home_pad), off_pad_m=round(math.hypot(t.x - self.pad[0], t.y - self.pad[1]), 2),
                       relieved=h["num"])
        self.set_state("landed")
        self.handover = None
        self.job = None

    # ----- the mission end (trickle) on the roles we have now ----------------------------------
    def trickle_home(self):
        """T7r2's trickle home, with the routes for the role we have NOW (the roster's view).
        D63: while we wait for GO HOME our swap may be finished (the GCS's HANDOVER after the
        mission end): then we go home at once in the first wave (_end_relieved_home)."""
        if getattr(self.sc, "end_d63", False):
            self.wait_for(lambda: "home" in self.grants or self.handover is not None, "GO HOME")
            if self.handover is not None and "home" not in self.grants:
                return self._end_relieved_home()
            if getattr(self, "end_wave_grant", False) and not getattr(self, "end_formation", False):
                return self._end_wave_home()
        plan = self.plan
        self.plan = self.view
        self.view.roles = dict(self.view.roles)
        if self.role in ("surveyor", "relay"):
            self.view.roles[self.name] = (self.role, self.index)
        try:
            return SortieSurveyor.trickle_home(self)
        finally:
            self.plan = plan
