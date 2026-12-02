"""
swap_plan.py - task T9 (D53): the pre-flight swap schedule (task section 3) and its checks.

Pure functions (no simulator). Unit-tested in mission/tests/test_t9_swaps.py.

The planner simulates the whole mission after START on a time grid (swaps.plan_dt_s, 0.5 s):
  * the line's 9 surveyors on the shared schedule and the 4 relays on their D50 places;
  * every handover ("job"): a fresh spare takes off from its pad, flies out (45 m along its
    corridor track, then the scaled line, mission/swaps.py), trails its worker, comes down to
    20 m, takes over the duty; the tired drone climbs to 70 m, rides home, lands on a booked
    pad, swaps its battery (swap_s) and is a spare again;
  * the pads (D51 pairing: two take-offs / landings at once only on pads >= 24 m apart). A
    take-off or landing OCCUPIES its pad only while the drone is airborne and below
    R_SAFE + 1 m (Review 1 item 1, D51 clarified): lift-off to that height, or that height to
    touchdown. Above it the R_SAFE check of every pair covers it like any other airspace.
Jobs are chosen one by one, most urgent position first (earliest deadline), at a steady
cadence (one handover every `gap` seconds) so the start-up bunching is spread out; each job
is accepted only if its two flights keep R_SAFE + sep_margin_m from every other drone at every
sample. The planner then tries fewer spares until no schedule is found, and keeps the
smallest fleet that works (task 3: "chooses the fewest spares that keep every deadline...").

A drone's DEADLINE to leave its position = its take-off + cap - its trip home - reserve_s
(task 3), cap = plan_fraction x T_MAX_BATTERY. At the mission end the drones still working
must last through the trickle recall too (they leave one by one, D32).
"""

import math
import re
from dataclasses import dataclass, field

import numpy as np

from mission.mission_plan import start_stop_time, start_stop_distance
from mission.pads import can_pair, gate_y, track_y
from mission.planner import PlanError
from mission.swaps import Line, Rider, SwapCfg, side_offset_vec


# ---------------------------------------------------------------------------
# Small motion models (the same trapezoids as the T7r2 launch model)
# ---------------------------------------------------------------------------
def leg_xy(p, q, v, a_up, a_down, t):
    """Position t s into a straight rest-to-rest leg p -> q."""
    d = math.dist(p, q)
    if d < 1e-6:
        return p
    s = start_stop_distance(t, d, v, a_up, a_down)
    f = min(1.0, s / d)
    return (p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1]))


def vertical_z(z0, z1, rate, t):
    if t <= 0:
        return z0
    dz = z1 - z0
    T = abs(dz) / rate
    return z1 if t >= T else z0 + math.copysign(rate * t, dz)


def lift_z(sc, tau):
    """T12-41: the height of a lift tau seconds after it leaves the pad: up to lift_hover_z, a pause
    of lift_hover s there, then the climb to the OUT layer. The pause takes up a late take-off: a
    track that climbs at 5 m/s at once can never be caught by a drone capped at 5 m/s (a lift-off
    1.5 s late already broke a mission in the dry run). lift_hover 0 = T9's lift."""
    z = tau * sc.climb
    if sc.lift_hover > 0.0 and z > sc.lift_hover_z:
        z = max(sc.lift_hover_z, (tau - sc.lift_hover) * sc.climb)
    return min(sc.out_alt, z)


def vrate(sc, z0, z1):
    """T12-9: the vertical speed of a planned move from z0 to z1 (up: the climb; down: the descent)."""
    return sc.climb if z1 >= z0 else sc.descent


def nearest_miss(whys, default=""):
    """T9-76: of the reasons one handover try was refused (every spare, side and angle), the one
    that came NEAREST to working: a separation miss (the largest distance) beats a late or
    early spare, which beats "not ready", which beats a point outside the fence / not a straight
    part (geometry ruled it out before anything was flown). Diagnostics only."""
    def rank(w):
        if w.startswith("radio cut-off"):
            return (4, 0.0)                 # (T9-80: it passed every other check)
        if w.startswith("separation") or w.startswith("relay window vs committed"):
            m = re.search(r"(-?\d+(?:\.\d+)?) m", w)
            return (3, float(m.group(1)) if m else 0.0)
        if "outside the fence" in w or "not a straight part" in w:
            return (0, 0.0)
        if "not ready" in w or "before the formation's take-offs end" in w:
            return (1, 0.0)
        return (2, 0.0)
    whys = [w for w in whys if w]
    return max(whys, key=rank) if whys else default


class Track:
    """One drone's flight on the planner's grid: arrays of x, y, z for grid indices i0..i1-1
    (z <= airborne_m counts as on the ground: not airborne)."""

    def __init__(self, name, what, i0, xs, ys, zs):
        self.name, self.what, self.i0 = name, what, i0
        self.xyz = np.stack([np.asarray(xs, float), np.asarray(ys, float), np.asarray(zs, float)], axis=1)

    @property
    def i1(self):
        return self.i0 + len(self.xyz)


class Grid:
    def __init__(self, t_from, t_to, dt):
        self.t0, self.dt = float(t_from), float(dt)
        self.n = int(math.ceil((t_to - t_from) / dt)) + 1

    def t(self, i):
        return self.t0 + i * self.dt

    def i(self, t):
        return int(round((t - self.t0) / self.dt))

    def times(self, i0, i1):
        return self.t0 + np.arange(i0, i1) * self.dt


# ---------------------------------------------------------------------------
# The schedule's records
# ---------------------------------------------------------------------------
@dataclass
class Job:
    num: int
    kind: str                 # "surveyor" or "relay"
    pos: int                  # lane index or relay key
    spare: str
    tired: str
    pad_from: tuple           # the spare's pad
    launch_t: float           # GRANT launch (the spare's take-off starts)
    handover_t: float         # the duty passes to the spare
    delay_s: float = 0.0      # surveyor: the spare trails the worker by this (s; < 0: ahead)
    side_m: float = 0.0       # surveyor (lane 0): the spare comes in this far east of the worker
    side_deg: float = 0.0     # relay (beside, T9-73): the side point turned this far toward the next relay
    arrive_t: float = 0.0     # the spare is in place (trailing at 45 m / over its relay place)
    down_t: float = 0.0       # surveyor: the spare starts down to 20 m (relay: joins the chain)
    leave_t: float = 0.0      # relay: the old relay stops counting (above relay_leave_z_m)
    close_t: float = 0.0      # surveyor: the spare is back on the shared schedule
    ride_t: float = 0.0       # surveyor (T9-111): the spare starts its ride from the corridor exit (0 = at once)
    lock_dx_m: float = 0.0    # surveyor (T9-166): its ride locks onto the line this far east of the west zone's edge
    wait_back_m: float = 0.0  # surveyor (T9-168, as T9X-C16): it waits for its ride this far back from the corridor exit
    land_pad: tuple = None
    gate_t: float = 0.0       # the tired drone reaches its pad gate
    land_t: float = 0.0       # ... is on the pad
    ready_t: float = 0.0      # ... battery swapped: a spare again
    tired_takeoff_t: float = 0.0
    tired_deadline_t: float = 0.0
    spare_deadline_t: float = 0.0
    info: dict = field(default_factory=dict)

    def row(self):
        """Every field at FULL precision, with info (the planned gate wait): a spare joins its
        worker when the worker's path comes past it, so its arrival is a step function of its
        launch time, and a schedule saved rounded to 0.1 s rebuilt differently (verify: 8.6 m
        instead of 23 m; T9 Review 1 search)."""
        return {k: (float(v) if isinstance(v, float) else v) for k, v in self.__dict__.items()}


# ---------------------------------------------------------------------------
# The planner
# ---------------------------------------------------------------------------
class SwapPlanner:
    """Everything needed to build and check one schedule (see the module doc).

    plan      the T7r2 MissionPlan of the formation (lanes, relays, chain geometry, pads)
    roster    {"surveyor": {lane: name}, "relay": {key: name}} the formation
    takeoff   {name: abs sim s} the formation's take-off times
    spares    {name: (kind, pad)} rotation spares parked on their pads
    t0        START (abs sim s); end_t the planned mission end (last marker + cycles)."""

    def __init__(self, plan, cfg, params, roster, takeoff, spares, t0, end_t, grid_pads, busy_until=0.0,
                 failure_spares=()):
        self.plan, self.cfg, self.params = plan, cfg, params
        self.sc = sc = SwapCfg(cfg, params)
        self.m = cfg["mission"]
        self.air = cfg["fleet"]["airborne_above_m"]
        self.roster = {"surveyor": dict(roster["surveyor"]), "relay": dict(roster["relay"])}
        self.takeoff = dict(takeoff)
        self.spares0 = dict(spares)
        self.t0, self.end_t = float(t0), float(end_t)
        self.pads_all = [tuple(p) for p in grid_pads]
        self.busy_until = busy_until          # no spare take-off before this (the formation launch)
        self.failure_spares = list(failure_spares)
        self.line = Line(plan, t0, horizon_s=end_t - t0 + 2400.0)
        self.horizon = end_t + 1500.0
        # (from well before START: spares for the first reliefs may take off before it)
        self.grid = Grid(t0 - 300.0, self.horizon, sc.dt)
        self.pass_s = plan.sorties["timeline"]["pass_s"] if plan.sorties.get("timeline") else 53.0
        self._prepare()

    # ----- fixed parts: the line and the relay places ------------------------------------------
    def _prepare(self):
        g, plan, sc = self.grid, self.plan, self.sc
        ts = g.times(0, g.n)
        self.ly = np.array([self.line.y(t) for t in ts])
        geo = plan.relay_geo
        self.rel = {}                                   # n -> array (n_grid, n, 2)
        nr = plan.n_relays
        for n in (nr, nr + 1):
            arr = np.zeros((g.n, n, 2))
            for i in range(g.n):
                if i % 2 == 0 or i == g.n - 1:          # every other sample, the rest interpolated
                    pts = geo.points((plan.x_near, self.ly[i]), n)
                    arr[i] = [(p[0], p[1]) for p in pts]
            for i in range(1, g.n - 1, 2):
                arr[i] = 0.5 * (arr[i - 1] + arr[i + 1])
            self.rel[n] = arr
        self.home_s = {}                                # (kind, pos) -> worst trip home (s)
        self._core_cache = {}                           # trips home up to the corridor (cached)
        self._ride_cache = {}                           # spares' rides out (cached)
        self.gate_x = plan.gate_x

    # ----- times -------------------------------------------------------------------------------
    def takeoff_climb_s(self):
        sc = self.sc
        return sc.overhead + sc.out_alt / sc.climb

    def takeoff_op(self, L):
        """(from, to) the pad is OCCUPIED by a take-off commanded at L (Review 1 item 1, D51
        clarified): from lift-off (after arming, takeoff_overhead_s) until the drone is above
        low_z = R_SAFE + 1 m. Arming on the ground does not count (D48 b: parked)."""
        sc = self.sc
        a = L + sc.overhead
        if sc.column_ops:
            # Timing feedback (owner, 29 Nov; b014-b015: 56 landers waited 52 s each over their pad
            # for a take-off nearby): the run-time column check holds a lander on a pad < 24 m away
            # for the WHOLE climb and the first part of the way out, so the plan books that much
            return a, a + sc.out_alt / sc.climb + sc.column_leave_s
        return a, a + min(sc.low_z, sc.out_alt) / sc.climb

    def _note_low(self, name, a, tinfo):
        """T9-167: remember a landing's LOW part (from R_SAFE + 1 m to touchdown) for the pad-use check."""
        if not hasattr(self, "_op_low"):
            self._op_low = {}
        self._op_low[(name, round(a, 3))] = (tinfo["low_t"], tinfo["land_t"])

    def low_interval(self, a, b, name, what):
        """T9-167: the part of a pad operation (a, b) when its drone is airborne BELOW R_SAFE + 1 m over
        the pad - D51 as clarified by the Manager (T9 Review 1 item 1): only that counts as pad USE.
        With column_ops the operations booked for the pairing rule are longer (the whole column);
        without it the two are the same."""
        sc = self.sc
        if what == "take-off":
            return a, min(b, a + min(sc.low_z, sc.out_alt) / sc.climb)
        lo = getattr(self, "_op_low", {}).get((name, round(a, 3)))
        return lo if lo is not None else (a, b)

    def land_op_from(self, tinfo):
        """When a landing starts to occupy its pad's neighbourhood: the descent's start over the pad
        with column_ops (as the run-time column check sees it), else only once it is low (low_z)."""
        return tinfo["down_t"] if self.sc.column_ops else tinfo["low_t"]

    def _descent_s(self, dz):
        sc = self.sc
        return start_stop_time(dz, sc.land_descent, sc.land_descent_a * 0.8, sc.land_descent_a * 0.8)

    def deadline(self, kind, pos, takeoff_t):
        return takeoff_t + self.sc.cap_s - self.home_time(kind, pos) - self.sc.reserve_s

    def home_time(self, kind, pos):
        """The worst trip home (s) from position (kind, pos): leave the duty -> landed, over a
        whole cycle of start times, to the farthest pad."""
        key = (kind, pos)
        if key not in self.home_s:
            worst = 0.0
            far_pad = min(self.pads_all, key=lambda p: p[0])
            for k in range(0, int(2 * self.pass_s), 4):
                H = self.t0 + 2 * self.pass_s + k
                if kind == "surveyor":
                    tr, info = self.tired_surveyor_track("x", pos, H, far_pad)
                else:
                    tr, info = self.tired_relay_track("x", pos, H, far_pad, H + 10.0)
                worst = max(worst, info["land_t"] - H)
            self.home_s[key] = worst
        return self.home_s[key]

    # ----- the flights of one job ----------------------------------------------------------------
    def _rider_samples(self, mode, t, x, y, x_goal, delay=0.0, vy=0.0, t_stop=None, step=0.1, until_done=False,
                       lock_dx=0.0):
        """Step a Rider and sample it on the grid from grid time >= t. Stops when it is done
        (mode home) or at t_stop (mode out: it keeps trailing). Returns (samples, rider)."""
        g, sc = self.grid, self.sc
        r = Rider(sc, self.line, mode, t, x, y, x_goal, delay, 0.0, vy, lock_dx=lock_dx)
        i = max(0, int(math.ceil((t - g.t0) / g.dt - 1e-9)))
        out = []
        limit = t + 1200.0
        self._last_arrive = None
        while True:
            ti = g.t(i)
            while r.t < ti - 1e-9:
                r.step(min(step, ti - r.t))
                if r.done and self._last_arrive is None:
                    self._last_arrive = r.t
            out.append((ti, r.x, r.y))
            i += 1
            if (mode == "home" or until_done) and r.done:
                break
            if t_stop is not None and ti >= t_stop:
                break
            if r.t > limit:
                raise PlanError(f"rider {mode} did not finish")
        return out, r

    def _ride_out(self, t_ride, p_exit, x_goal, delay, lock_dx=0.0):
        """The out-ride of a surveyor spare from the corridor point at t_ride until it trails
        (cached: many candidate handovers share it). Returns (grid samples [(t, x, y)] up to
        the arrival, arrival time)."""
        key = (round(t_ride, 2), round(p_exit[0], 2), round(p_exit[1], 2), round(x_goal, 2), round(delay, 3), round(lock_dx, 2))
        hit = self._ride_cache.get(key)
        if hit is None:
            samples, r = self._rider_samples("out", t_ride, p_exit[0], p_exit[1], x_goal, delay, until_done=True,
                                             lock_dx=lock_dx)
            hit = (samples, self._last_arrive)
            if len(self._ride_cache) > 20000:
                self._ride_cache.clear()
            self._ride_cache[key] = hit
        return hit

    def spare_surveyor_track(self, name, lane, pad, L, H, delay, side=0.0, lock_dx=None, wait_back=None):
        """The spare's flight for a surveyor job: (Track, info). info: arrive_t (trailing at
        45 m), down_t (starts down), close_t (back on the schedule).
        side != 0 (lane 0, decision T9-3): the spare flies the worker's own schedule (delay 0)
        `side` metres east of it, half a lane spacing, comes down there, and after the handover
        slides sideways onto the lane (slide_mps, slide_accel_mps2) once the tired drone has
        climbed slide_wait_s."""
        sc, g, plan = self.sc, self.grid, self.plan
        ty = track_y(pad, plan.track_m)
        x_lane = plan.lane_x[lane]
        x_goal = x_lane + side
        t_climb = L + sc.overhead
        t_top = t_climb + sc.lift_hover + sc.out_alt / sc.climb + sc.top_settle     # (T10: a pause at the top, 0 in T9's modes)
        d1 = abs(ty - pad[1])
        T1 = start_stop_time(d1, sc.v, sc.start_a, sc.a)
        # T9-168 (as T9X-C16): the spare may wait for its ride wait_back metres back from the corridor
        # exit toward the apron (two lane spares of one pass waiting at the exit 14-18 m apart, d48)
        if wait_back is None:
            wait_back = getattr(self, "_wait_back", 0.0)
        wait_back = float(wait_back) if sc.ride_slack_s > 0 else 0.0
        p_exit = (sc.exit_x - wait_back, ty)
        d2 = math.dist((pad[0], ty), p_exit)
        T2 = start_stop_time(d2, sc.v, sc.start_a, sc.a)
        t_exit = t_top + T1 + T2
        # T9-111: wait ride_slack_s at the exit, then ride (the arrival is a step function of the ride's
        # start: planned at the step's edge, any small delay cost a whole pass of the line)
        t_ride = t_exit + sc.ride_slack_s
        down_t = H - sc.handover_s - (sc.out_alt - sc.alt) / sc.descent - sc.settle
        if side:
            delay = 0.0
            T_slide = start_stop_time(abs(side), sc.slide_v, sc.slide_a, sc.slide_a)
            close_s = sc.slide_wait_s + T_slide
        else:
            close_s = sc.trail_m / sc.close_mps
        close_t = H + close_s
        if lock_dx is None:                       # (T9-166: the try loop's current option)
            lock_dx = getattr(self, "_lock_dx", 0.0)
        lock_dx = float(lock_dx)
        samples, arrive_t = self._ride_out(t_ride, p_exit, x_goal, delay, lock_dx)
        xs, ys, zs = [], [], []
        i0 = max(0, int(math.ceil((L - g.t0) / g.dt - 1e-9)))
        ride = {round(t, 6): (x, y) for t, x, y in samples}
        for i in range(i0, g.i(close_t) + 1):
            t = g.t(i)
            if t < t_climb:
                x, y, z = pad[0], pad[1], 0.0
            elif t < t_top:
                x, y, z = pad[0], pad[1], lift_z(sc, t - t_climb)
            elif t < t_top + T1:
                (x, y), z = leg_xy(pad, (pad[0], ty), sc.v, sc.start_a, sc.a, t - t_top), sc.out_alt
            elif t < t_exit:
                (x, y), z = leg_xy((pad[0], ty), p_exit, sc.v, sc.start_a, sc.a, t - t_top - T1), sc.out_alt
            elif t < t_ride:
                (x, y), z = p_exit, sc.out_alt                # (T9-111: the wait at the exit)
            else:
                if t <= samples[-1][0] + 1e-9:
                    x, y = ride.get(round(t, 6), samples[-1][1:])
                else:                                 # trailing: exactly the worker's path, late
                    x, y = x_goal, self.line.y(t - delay)
                if t >= H and side:
                    (x, _y), y = leg_xy((x_goal, 0.0), (x_lane, 0.0), sc.slide_v, sc.slide_a, sc.slide_a,
                                        t - H - sc.slide_wait_s), self.line.y(t)
                elif t >= H:
                    # back on the schedule: the delay shrinks at close_mps (the spare closes up)
                    left = max(0.0, 1.0 - (t - H) / close_s)
                    x, y = x_lane, self.line.y(t - delay * left)
                z = vertical_z(sc.out_alt, sc.alt, sc.descent, t - down_t)
            xs.append(x)
            ys.append(y)
            zs.append(z)
        return Track(name, "spare", i0, xs, ys, zs), {"arrive_t": arrive_t, "down_t": down_t, "close_t": close_t,
                                                      "ride_t": t_ride if sc.ride_slack_s > 0 else 0.0,
                                                      "lock_dx_m": lock_dx, "wait_back_m": wait_back}

    def tired_surveyor_track(self, name, lane, H, land_pad, gate_wait=0.0):
        """The tired surveyor from the handover: climb to 70 m on its lane's schedule, ride
        home, corridor to the pad gate, (wait,) approach, land. (Track, info)."""
        sc, g = self.sc, self.grid
        key = ("S", lane, round(H, 3))
        core = self._core_cache.get(key)
        if core is None:
            x_lane = self.plan.lane_x[lane]
            vr = vrate(sc, sc.alt, sc.back_alt)               # (T12-9: HOME may be below the work layer)
            T_v = abs(sc.back_alt - sc.alt) / vr
            t_up = H + T_v + sc.top_settle  # (T10: a pause at the top, 0 in T9's modes)
            yl, vyl = self.line.yv(t_up)
            i0 = g.i(H) if g.t(g.i(H)) >= H - 1e-9 else g.i(H) + 1
            # T12-4 (T10 Review 3 item 1b): moving with the line at 9.5 m/s WHILE climbing at 5 m/s
            # is 10.7 m/s in 3D; the governor caps the drone at 10, so it fell 6 m behind its track
            # on every climb home (and 8 m behind at the next turn: a hold, and the line left it).
            # With tired_v3d_mps the track's own speed along the lane is capped while it climbs, so
            # that its 3D speed stays at that value: the drone ends the climb a few metres behind
            # the line (y_lag) and rides home from there. None = T9's track exactly as before.
            y_climb = {}
            if sc.tired_v3d is not None:
                y_now = self.line.y(g.t(i0))
                for i in range(i0, g.i(t_up) + 2):
                    y_climb[i] = y_now
                    t = g.t(i)
                    vy = self.line.yv(t + 0.5 * g.dt)[1]
                    climbing = (t - H) < T_v
                    cap = math.sqrt(max(0.0, sc.tired_v3d ** 2 - vr ** 2)) if climbing else sc.tired_v3d
                    y_now += max(-cap, min(cap, vy)) * g.dt
                yl = y_climb[g.i(t_up)] if abs(g.t(g.i(t_up)) - t_up) < 1e-9 else \
                    y_climb[g.i(t_up)] + (y_climb[g.i(t_up) + 1] - y_climb[g.i(t_up)]) * (t_up - g.t(g.i(t_up))) / g.dt
            samples, r = self._rider_samples("home", t_up, x_lane, yl, sc.west_x, vy=vyl)
            ride = {round(t, 6): (x, y) for t, x, y in samples}
            pts = []
            for i in range(i0, g.i(r.t) + 1):
                t = g.t(i)
                if t < t_up:
                    pts.append((x_lane, y_climb.get(i, self.line.y(t)), vertical_z(sc.alt, sc.back_alt, vr, t - H)))
                else:
                    x, y = ride.get(round(t, 6), samples[-1][1:])
                    pts.append((x, y, sc.back_alt))
            core = (i0, pts, r.t, [(r.x, r.y)])
            self._core_cache[key] = core
        return self._home_tail(name, core, land_pad, gate_wait)

    def _home_tail(self, name, core, land_pad, gate_wait):
        """core = (i0, [(x, y, z)] from the handover to the corridor, t at its end, [corner
        points of the legs to fly at 70 m before the gate]). Adds the legs to the pad gate, the
        gate wait, the approach and the landing."""
        sc, g, plan = self.sc, self.grid, self.plan
        i0, pts, t_exit, corners = core
        gate = (self.gate_x, gate_y(land_pad, plan.track_m))
        legs_pts = list(corners) + [gate]
        legs = [start_stop_time(math.dist(a, b), sc.v, sc.start_a, sc.a) for a, b in zip(legs_pts, legs_pts[1:])]
        t_gate = t_exit + sum(legs)
        appr = start_stop_time(math.dist(gate, land_pad), sc.queue_v, sc.queue_a, sc.queue_a)
        t_go = t_gate + gate_wait
        t_down = t_go + appr
        T_desc = self._descent_s(sc.back_alt - sc.land_from)
        t_land = t_down + T_desc + sc.land_s
        # below low_z (R_SAFE + 1 m) from here on: the pad is occupied (Review 1 item 1)
        if sc.low_z >= sc.land_from:
            t_low = t_down + T_desc * (sc.back_alt - sc.low_z) / (sc.back_alt - sc.land_from)
        else:
            t_low = t_down + T_desc + sc.land_s * (sc.land_from - sc.low_z) / sc.land_from
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        zs = [p[2] for p in pts]
        for i in range(i0 + len(pts), g.i(t_land) + 1):
            t = g.t(i)
            if t < t_gate:
                tt, k = t - t_exit, 0
                while k < len(legs) - 1 and tt > legs[k]:
                    tt -= legs[k]
                    k += 1
                (x, y), z = leg_xy(legs_pts[k], legs_pts[k + 1], sc.v, sc.start_a, sc.a, tt), sc.back_alt
            elif t < t_go:
                (x, y), z = gate, sc.back_alt
            elif t < t_down:
                (x, y), z = leg_xy(gate, land_pad, sc.queue_v, sc.queue_a, sc.queue_a, t - t_go), sc.back_alt
            else:
                x, y = land_pad
                z = max(0.0, sc.back_alt - (sc.back_alt - sc.land_from) * min(1.0, (t - t_down) / T_desc)
                        - (sc.land_from * min(1.0, (t - t_down - T_desc) / sc.land_s) if t > t_down + T_desc else 0.0))
            xs.append(float(x))
            ys.append(float(y))
            zs.append(z)
        return Track(name, "tired", i0, xs, ys, zs), {"gate_t": t_gate, "approach_t": t_go, "down_t": t_down,
                                                     "land_t": t_land, "low_t": t_low}

    def relay_xy(self, i, key, win):
        """(x, y) of relay `key` (an int, or k + 0.5 for an inserted spare) at grid index i when
        the relay job win = (k, i_join, i_leave) is the one nearest in time (or None). The
        relays re-space SMOOTHLY (relay_respace_s) when the spare joins (4 -> 5) and when the
        old relay leaves (5 -> 4), as the real ones do at their catch-up speed."""
        if win is None:
            return self.relay_place(i, key)
        k, ij, il = win
        ins = k + 0.5
        R = max(1, int(round(self.sc.respace_s / self.grid.dt)))
        four = None if key == ins else self.relay_place(i, key)
        five = self.relay_place(i, key, insert_key=ins)
        if i < ij:
            return four if four is not None else five
        if i < ij + R:
            w = (i - ij) / R
            return five if four is None else (1 - w) * four + w * five
        if i < il:
            return five
        if key == ins:                                # after the leave: the spare is relay k
            four = self.relay_place(i, k)
        if i < il + R:
            w = (i - il) / R
            return (1 - w) * five + w * four
        return four

    def relay_place(self, i, key, insert_key=None):
        """(x, y) of relay `key` at grid index i; with insert_key (k + 0.5) in the chain too."""
        keys = sorted(list(self.roster["relay"]) + ([insert_key] if insert_key is not None else []))
        n = len(keys)
        return self.rel[n][min(i, self.grid.n - 1)][keys.index(key)]

    def relay_side_xy(self, i, key, sign, deg=0.0):
        """T9 Rev 2 (beside handover): the point relay_side_m to one side (sign +1 / -1) of relay
        `key`'s place at grid index i, across the chain (normal to the line from the previous
        relay - or the GCS - to the next one - or the line's west end).
        T9-73: deg > 0 turns the offset that many degrees from square toward the NEXT relay (the
        distance stays relay_side_m): near the GCS the V is only +-21..33 m wide and the square
        side point fell outside the fence."""
        keys = sorted(self.roster["relay"])
        n, r = len(keys), keys.index(key)
        i = max(0, min(i, self.grid.n - 1))
        P = self.rel[n][i]
        prev = P[r - 1] if r > 0 else np.array(self.plan.gcs_xyz[:2], float)
        nxt = P[r + 1] if r + 1 < n else np.array((self.plan.x_near, self.ly[i]), float)
        d = nxt - prev
        L = float(np.hypot(*d)) or 1.0
        return P[r] + side_offset_vec(d / L, sign, self.sc.relay_side_m, deg)

    def relay_slide_t(self, H, key=None):
        """Beside handover: the spare starts sliding into the place when the old relay (climbing
        straight up from 20 m at H) is above relay_slide_after_z_m."""
        sc = self.sc
        if key is None:
            return H + max(0.0, sc.relay_slide_z - sc.alt) / sc.climb        # (T9's own callers: 20 m relays)
        # T12-9: once the old relay is slide_dz from its own height, on its way to the HOME layer
        # (a relay already on that layer does not move vertically: the check alone decides)
        z = self.ralt(key)
        return H + min(sc.slide_dz, abs(sc.back_alt - z)) / vrate(sc, z, sc.back_alt)

    def ralt(self, key):
        """T12-9: the height relay `key` works at (two-height columns; else the work height)."""
        return float(getattr(self, "relay_alt", {}).get(key, self.sc.alt))

    def spare_relay_track(self, name, key, pad, L, H, side=0.0, side_deg=0.0):
        if self.sc.relay_beside:
            return self._spare_relay_beside(name, key, pad, L, H, side, side_deg)
        return self._spare_relay_insert(name, key, pad, L, H)

    def _spare_relay_beside(self, name, key, pad, L, H, side, side_deg=0.0):
        """T9 Rev 2: a relay job's spare, beside handover (no 5th relay): climb, corridor track to
        the gate x at 45 m, pursue the side point (relay_side_m across the chain from relay
        `key`'s place) at 45 m, down to 20 m there at down_t (it relays from there), duty at H,
        slide into the place once the old relay is above relay_slide_after_z_m."""
        sc, g, plan = self.sc, self.grid, self.plan
        sign = 1.0 if side >= 0 else -1.0
        ty = track_y(pad, plan.track_m)
        t_climb = L + sc.overhead
        t_top = t_climb + sc.lift_hover + sc.out_alt / sc.climb + sc.top_settle     # (T10: a pause at the top, 0 in T9's modes)
        T1 = start_stop_time(abs(ty - pad[1]), sc.v, sc.start_a, sc.a)
        p_gate = (self.gate_x, ty)
        T2 = start_stop_time(math.dist((pad[0], ty), p_gate), sc.v, sc.start_a, sc.a)
        t_gate = t_top + T1 + T2
        zr = self.ralt(key)                                   # (T12-9: this relay's own height)
        rel = hasattr(self, "relay_alt")
        T_down = abs(sc.out_alt - zr) / vrate(sc, sc.out_alt, zr) + sc.settle
        down_t = H - sc.handover_s - T_down
        leave_t = H + (min(sc.leave_dz, abs(sc.back_alt - zr)) / vrate(sc, zr, sc.back_alt) if rel
                       else (sc.leave_z - sc.alt) / sc.climb)
        t_slide = self.relay_slide_t(H, key if rel else None)
        if sc.relay_vertical:                                 # (T12-13: wait above, come down after the old one)
            down_t = H + sc.relay_vertical_lag
            t_slide = math.inf
        T_slide = start_stop_time(sc.relay_side_m, sc.slide_v, sc.slide_a, sc.slide_a)
        close_t = t_slide + T_slide
        if sc.relay_vertical:                                 # (T12-13: in the place once it has come down)
            close_t = down_t + abs(sc.out_alt - zr) / vrate(sc, sc.out_alt, zr) + sc.settle
        xs, ys, zs = [], [], []
        i0 = max(0, int(math.ceil((L - g.t0) / g.dt - 1e-9)))
        cur, arrive = None, None
        for i in range(i0, g.i(close_t) + 1):        # (the slot stands in again after close_t)
            t = g.t(i)
            if t < t_climb:
                x, y, z = pad[0], pad[1], 0.0
            elif t < t_top:
                x, y, z = pad[0], pad[1], lift_z(sc, t - t_climb)
            elif t < t_top + T1:
                (x, y), z = leg_xy(pad, (pad[0], ty), sc.v, sc.start_a, sc.a, t - t_top), sc.out_alt
            elif t < t_gate:
                (x, y), z = leg_xy((pad[0], ty), p_gate, sc.v, sc.start_a, sc.a, t - t_top - T1), sc.out_alt
            else:
                side_p = np.asarray(self.relay_place(i, key), float) if sc.relay_vertical else \
                    self.relay_side_xy(i, key, sign, side_deg)
                if t >= t_slide:
                    f = start_stop_distance(t - t_slide, sc.relay_side_m, sc.slide_v, sc.slide_a, sc.slide_a) \
                        / sc.relay_side_m
                    tgt = (1.0 - min(1.0, f)) * side_p + min(1.0, f) * self.relay_place(i, key)
                else:
                    tgt = side_p
                if cur is None:
                    cur = np.array(p_gate, float)
                fence = getattr(plan, "fence", None)
                following = not sc.relay_vertical and t < down_t and fence is not None and \
                    not fence.segment_inside((float(cur[0]), float(cur[1])), (float(tgt[0]), float(tgt[1])), 3.0)
                if following:
                    # T9-75 (model bug): as at run time (agents/swap.py, outbound), while the straight
                    # line to the side point leaves the fence the spare follows the relay's place (the
                    # model flew straight at a side point 27 m outside the fence: search rev2_ang)
                    tgt = np.asarray(self.relay_place(i, key), float)
                aim = tgt
                # (T12-19: with the vertical handover the target is the relay's own place; a place
                #  between the corridor's mouth and the west zone's edge made the spare dither 2 m short
                #  of that edge for ever and never arrive: straight there)
                if cur[0] < sc.west_x - 2.0 and tgt[0] > self.mouth_x() and \
                        not (sc.relay_vertical and tgt[0] <= sc.west_x):
                    aim = np.array((sc.west_x, max(-sc.exit_y, min(sc.exit_y, tgt[1]))), float)   # (T9-23)
                d = aim - cur
                dist = float(np.hypot(*d))
                stepm = sc.ride_v * g.dt
                cur = aim.copy() if dist <= stepm else cur + d * (stepm / dist)
                if arrive is None and not following and aim is tgt and dist <= 3.0:
                    arrive = t
                x, y = float(cur[0]), float(cur[1])
                z = vertical_z(sc.out_alt, zr, vrate(sc, sc.out_alt, zr), t - down_t) if t >= down_t else sc.out_alt
            xs.append(x)
            ys.append(y)
            zs.append(z)
        tr = Track(name, "spare", i0, xs, ys, zs)
        tr.job_kind = "relay"                       # (T9-99: the lane-ahead check looks at these)
        return tr, {"arrive_t": arrive if arrive is not None else math.inf,
                    "down_t": down_t, "leave_t": leave_t, "close_t": close_t,
                    "slide_t": t_slide}

    def _spare_relay_insert(self, name, key, pad, L, H):
        """A relay job's spare: climb, corridor track to the gate x at 45 m, along the chain
        path to above its insertion place (key + 0.5, rank between key and key + 1), down to
        20 m (joins: everyone re-spaces for 5), duty at H; the old relay climbs out and stops
        counting at leave_t; from then rank `key` of 4."""
        sc, g, plan = self.sc, self.grid, self.plan
        ins = key + 0.5
        ty = track_y(pad, plan.track_m)
        t_climb = L + sc.overhead
        t_top = t_climb + sc.lift_hover + sc.out_alt / sc.climb + sc.top_settle     # (T10: a pause at the top, 0 in T9's modes)
        T1 = start_stop_time(abs(ty - pad[1]), sc.v, sc.start_a, sc.a)
        p_gate = (self.gate_x, ty)
        T2 = start_stop_time(math.dist((pad[0], ty), p_gate), sc.v, sc.start_a, sc.a)
        t_gate = t_top + T1 + T2
        T_down = (sc.out_alt - sc.alt) / sc.descent + sc.settle
        join_t = H - sc.handover_s - T_down                   # starts down (the chain re-spaces for 5)
        leave_t = H + (sc.leave_z - sc.alt) / sc.climb
        # along the chain path from the gate to above the insertion place: modelled as a pursuit
        # of the place (at most ride_v), never earlier than t_gate
        xs, ys, zs = [], [], []
        i0 = max(0, int(math.ceil((L - g.t0) / g.dt - 1e-9)))
        cur = None
        arrive = None
        for i in range(i0, g.i(leave_t + 15.0) + 1):
            t = g.t(i)
            if t < t_climb:
                x, y, z = pad[0], pad[1], 0.0
            elif t < t_top:
                x, y, z = pad[0], pad[1], lift_z(sc, t - t_climb)
            elif t < t_top + T1:
                (x, y), z = leg_xy(pad, (pad[0], ty), sc.v, sc.start_a, sc.a, t - t_top), sc.out_alt
            elif t < t_gate:
                (x, y), z = leg_xy((pad[0], ty), p_gate, sc.v, sc.start_a, sc.a, t - t_top - T1), sc.out_alt
            else:
                win = (key, g.i(join_t), g.i(leave_t))
                tgt = self.relay_xy(i, ins, win) if t >= join_t else self._place_5(i, key)
                if cur is None:
                    cur = np.array(p_gate, float)
                aim = tgt
                if cur[0] < sc.west_x - 2.0 and tgt[0] > self.mouth_x():
                    # decision T9-23: along the corridor to its mouth first, as the real drone does
                    # on the chain path (the straight line from the gate left the corridor by up to
                    # 43 m in the model, so the planner checked flights that never happen)
                    aim = np.array((sc.west_x, max(-sc.exit_y, min(sc.exit_y, tgt[1]))), float)
                d = aim - cur
                dist = float(np.hypot(*d))
                stepm = sc.ride_v * g.dt
                cur = aim.copy() if dist <= stepm else cur + d * (stepm / dist)
                if arrive is None and aim is tgt and dist <= 3.0:
                    arrive = t
                x, y = float(cur[0]), float(cur[1])
                z = vertical_z(sc.out_alt, sc.alt, sc.descent, t - join_t) if t >= join_t else sc.out_alt
            xs.append(x)
            ys.append(y)
            zs.append(z)
        tr = Track(name, "spare", i0, xs, ys, zs)
        tr.job_kind = "relay"                       # (T9-99)
        return tr, {"arrive_t": arrive if arrive is not None else math.inf,
                    "down_t": join_t, "leave_t": leave_t, "close_t": leave_t + 15.0}

    def mouth_x(self):
        """x of the corridor's mouth into the forest (the first x where the fence is wider than
        the corridor), from the fence polygon."""
        if getattr(self, "_mouth_x", None) is None:
            fence, x = self.plan.fence, self.sc.exit_x
            ys = self.sc.exit_y + 15.0
            while x < self.sc.west_x + 20.0 and fence.depth(x, ys) < 0.0:
                x += 0.5
            self._mouth_x = x
        return self._mouth_x

    def _place_5(self, i, key):
        """Where the spare waits at 45 m before joining: over its insertion place for 5."""
        return self.relay_place(i, key + 0.5, insert_key=key + 0.5)

    def tired_relay_track(self, name, key, H, land_pad, leave_t, gate_wait=0.0):
        """The old relay from the handover: climbs on its place (rank key of 5) to the leave
        height, then straight up to 70 m where it is, then home: to the corridor exit if it is in
        the forest, along the corridor to its pad gate, (wait,) approach, land."""
        sc, g = self.sc, self.grid
        ck = ("R", key, round(H, 3), round(leave_t, 3))
        core = self._core_cache.get(ck)
        if core is None:
            ins = None if sc.relay_beside else key + 0.5      # (beside: the chain stays at 4)
            i_leave = g.i(leave_t)
            zr = self.ralt(key)                               # (T12-9: from this relay's height to the HOME layer,
            vr = vrate(sc, zr, sc.back_alt)                   #  up or down)
            t_up = H + abs(sc.back_alt - zr) / vr + sc.top_settle  # (T10: a pause at the top, 0 in T9's modes)
            follow = sc.relay_follow_climb and sc.relay_beside           # T9-74
            p_up = tuple(float(c) for c in self.relay_place(g.i(t_up) if follow else i_leave, key, insert_key=ins))
            i0 = g.i(H) if g.t(g.i(H)) >= H - 1e-9 else g.i(H) + 1
            pts = []
            for i in range(i0, g.i(t_up) + 1):
                t = g.t(i)
                if t < leave_t or follow:
                    x, y = self.relay_place(i, key, insert_key=ins)
                else:
                    x, y = p_up
                pts.append((float(x), float(y), vertical_z(zr, sc.back_alt, vr, t - H)))
            if sc.tired_v3d is not None and pts:
                # T12-4, for relays: a column relay's place moves at up to the line's speed; with
                # the 5 m/s climb on top the track asked for more than 10 m/s in 3D. The track now
                # follows its place no faster than the cap allows while it climbs, and the legs
                # home start from where it really is at the top.
                q = np.array(pts[0][:2], float)
                out = [pts[0]]
                for k in range(1, len(pts)):
                    climbing = abs(pts[k][2] - pts[k - 1][2]) > 1e-9
                    cap = (math.sqrt(max(0.0, sc.tired_v3d ** 2 - vr ** 2)) if climbing else sc.tired_v3d) * g.dt
                    d = np.array(pts[k][:2], float) - q
                    dist = float(np.hypot(d[0], d[1]))
                    q = q + d * (min(1.0, cap / dist) if dist > 1e-9 else 0.0)
                    out.append((float(q[0]), float(q[1]), pts[k][2]))
                pts = out
                p_up = (pts[-1][0], pts[-1][1])
            corners = [p_up]
            if p_up[0] > sc.forest_x:                                  # (T11: was -250, the 500 m world's edge)
                yc = max(-sc.home_exit_y, min(sc.home_exit_y, p_up[1]))     # (Rev 2: fan out in the V)
                if abs(p_up[1]) > sc.home_exit_y:
                    # decision T9-22: first to the forest side of the corridor mouth, then along
                    # the corridor (the straight line clipped the fence corner: dry run 7)
                    corners.append((sc.west_x, yc))
                corners.append((sc.exit_x, yc))
            core = (i0, pts, g.t(i0 + len(pts)), corners)
            self._core_cache[ck] = core
        return self._home_tail(name, core, land_pad, gate_wait)

    # ----- the standard positions of the working drones ----------------------------------------
    def slot_index(self, kind, pos):
        lanes = sorted(self.plan.lane_x)
        if kind == "surveyor":
            return lanes.index(pos)
        return len(lanes) + sorted(self.roster["relay"]).index(pos)

    def workers(self, i0, i1, windows, skips):
        """Array (i1 - i0, slots, 3) of the working drones on their standard places (NaN where a
        job's own tracks stand in). windows: [(key, i_join, i_handover, i_leave)] relay jobs (the
        chain has 5 relays from i_join to i_leave). skips: [(slot, i_from, i_to)]."""
        plan, sc = self.plan, self.sc
        lanes = sorted(plan.lane_x)
        keys = sorted(self.roster["relay"])
        n = i1 - i0
        out = np.full((n, len(lanes) + len(keys), 3), np.nan)
        for j, lane in enumerate(lanes):
            out[:, j, 0] = plan.lane_x[lane]
            out[:, j, 1] = self.ly[i0:i1]
            out[:, j, 2] = sc.alt
        r4 = self.rel[len(keys)][i0:i1]
        for j, k in enumerate(keys):
            out[:, len(lanes) + j, :2] = r4[:, j]
            out[:, len(lanes) + j, 2] = sc.alt
        R = max(1, int(round(sc.respace_s / self.grid.dt)))
        for key, ij, ih, il in windows:
            a, b = max(ij, i0), min(il + R, i1)
            for i in range(a, b):
                for j, k in enumerate(keys):
                    out[i - i0, len(lanes) + j, :2] = self.relay_xy(i, k, (key, ij, il))
        for slot, fa, fb in skips:
            a, b = max(fa, i0), min(fb, i1)
            if a < b:
                out[a - i0:b - i0, slot, :] = np.nan
        return out

    def _min_dist(self, tr, others):
        """Smallest 3D distance between track tr (airborne samples only) and others: an array
        aligned with tr ((len, k, 3), NaN = absent). Returns (d, index of the sample, k)."""
        a = tr.xyz
        if others.size == 0:
            return math.inf, None, None
        d = np.linalg.norm(others - a[:, None, :], axis=2)
        both = (a[:, 2] > self.air)[:, None] & (others[:, :, 2] > self.air)
        d = np.where(both & ~np.isnan(d), d, np.inf)
        k = int(np.argmin(d))
        i, j = divmod(k, d.shape[1])
        return float(d[i, j]), i, j

    def _track_slice(self, tr, i0, i1):
        """tr's samples on [i0, i1) as (i1 - i0, 3), NaN outside it."""
        out = np.full((i1 - i0, 3), np.nan)
        a, b = max(tr.i0, i0), min(tr.i1, i1)
        if a < b:
            out[a - i0:b - i0] = tr.xyz[a - tr.i0:b - tr.i0]
        return out

    def tracks_fence_depth(self, tracks):
        """T9-78: (smallest fence depth m, drone name) over the airborne samples of `tracks`
        (every second, as full_check), or None when the check is off or there is no fence."""
        fence = getattr(self.plan, "fence", None)
        if fence is None or self.sc.track_fence_m is None:
            return None
        worst = (math.inf, None)
        for tr in tracks:
            for k in range(0, len(tr.xyz), 2):
                x, y, z = tr.xyz[k]
                if z > self.air:
                    dpt = fence.depth(float(x), float(y))
                    if dpt < worst[0]:
                        worst = (dpt, tr.name)
        return worst

    def line_dir(self, i):
        """+1 / -1: the line's direction of travel in y at grid index i (during a turn, where the
        line stands still, the direction it will take next); 0 if it never moves again."""
        n = len(self.ly)
        i = max(0, min(i, n - 1))
        a, b = max(0, i - 2), min(n - 1, i + 2)
        d = self.ly[b] - self.ly[a]
        k = b
        while abs(d) < 1e-6 and k < n - 1:
            k = min(n - 1, k + 4)
            d = self.ly[k] - self.ly[i]
        return 0 if abs(d) < 1e-6 else (1 if d > 0 else -1)

    def tracks_lane_ahead(self, tracks):
        """T9-99: (smallest distance m AHEAD of a sweeping surveyor, in that lane's strip, of a
        relay job's spare at the survey layer, (drone, lane, t)) over `tracks`, or None (off, or
        never in a strip ahead within lane_ahead_clear_m). b009: relay 3's side point and its slide
        lay ~25-35 m ahead of surveyor 0 on lane 0's track; the surveyor's run-time safety hold
        (which brakes for a slower drone ahead) held it ~12 s in every run: the line broke apart
        and the radio chain with it. The planner's 24 m distance check passed (the spare is
        24-35 m away), so the plan itself must keep the lane ahead of a surveyor free."""
        sc = self.sc
        if sc.lane_ahead_m is None:
            return None
        lanes = sorted(self.plan.lane_x.items())
        worst = None
        for tr in tracks:
            if getattr(tr, "job_kind", None) != "relay":
                continue
            for k in range(0, len(tr.xyz), 2):
                x, y, z = tr.xyz[k]
                if not (self.air < z <= sc.alt + 8.0):
                    continue                          # (above the survey layer: not in a lane's way)
                i = tr.i0 + k
                if i >= len(self.ly):
                    break
                dr = self.line_dir(i)
                for lane, lx in lanes:
                    if abs(x - lx) >= sc.lane_strip_m:
                        continue
                    ahead = (y - self.ly[i]) * dr
                    if 0.0 < ahead < sc.lane_ahead_m and (worst is None or ahead < worst[0]):
                        worst = (float(ahead), (tr.name, lane, round(self.grid.t(i), 1)))
        return worst

    def tracks_lane_hold(self, tracks, collect=None):
        """T9-109 (replaces T9-99's flat strip when swaps.lane_rule is "hold"): would a sweeping
        surveyor's RUN-TIME safety hold fire against a relay job's spare, on the plan's own
        positions and speeds? The hold (mission/safety.py braking_conflict, run by the surveyor)
        fires when the surveyor moves TOWARD the spare and the distance is below
            R_SAFE + runtime buffer + hold_margin_m + closing x hold_reaction_s + closing^2 / (2 a)
        (closing = the surveyor's speed toward it minus the spare's speed away from it), and only
        for a drone its cpa_filter keeps (predicted closest approach inside R_SAFE + margin). The plan
        must keep `lane_hold_slack_m` more than that, so the flown drift (2-4 m in b009) does not
        wake it. A spare level with the surveyor, behind it, or moving away as fast is harmless;
        the strip rule banned all of those and left relay 3 no place at the V-forest corner
        (0/263 complete plans, rev2_la ... rev2_mb). b009: spare 23 sliding ~25-38 m ahead of
        surveyor 0 at 2-4 m/s while it swept at 9.3 m/s: closing ~6 m/s, limit ~38 m: flagged.
        Returns (shortfall m = limit + slack - d, (drone, lane, t, d, limit)) of the worst sample,
        or None (off, or clear everywhere). collect: a list to append every flagged sample to
        (t, drone, lane, d, limit), for analysis."""
        sc = self.sc
        if sc.lane_rule != "hold":
            return None
        g = self.grid
        dt = g.dt
        r_run = sc.r_safe + sc.runtime_buffer_m
        a = sc.hold_brake_accel
        vly = np.gradient(self.ly, dt) if len(self.ly) > 1 else np.zeros_like(self.ly)
        lanes = sorted(self.plan.lane_x.items())
        worst = None
        for tr in tracks:
            if getattr(tr, "job_kind", None) != "relay" or len(tr.xyz) < 2:
                continue
            P = np.asarray(tr.xyz, float)
            V = np.gradient(P, dt, axis=0)
            idx = np.arange(tr.i0, tr.i0 + len(P))
            ok = (P[:, 2] > self.air) & (idx < len(self.ly))
            if not ok.any():
                continue
            P, V, idx = P[ok], V[ok], idx[ok]
            sy, svy = self.ly[idx], vly[idx]
            for lane, lx in lanes:
                d_vec = P - np.stack([np.full_like(sy, lx), sy, np.full_like(sy, sc.alt)], axis=1)
                d = np.linalg.norm(d_vec, axis=1)
                d = np.where(d < 1e-6, 1e-6, d)
                u = d_vec / d[:, None]
                toward = u[:, 1] * svy                      # surveyor velocity (0, vy, 0) toward it
                closing = np.maximum(0.0, toward - np.sum(u * V, axis=1))
                limit = r_run + sc.hold_margin_m + closing * sc.hold_reaction_s + closing ** 2 / (2.0 * a)
                # the surveyor's hold sees only a drone whose closest approach (both keep their
                # velocities, over its braking horizon) comes inside R_SAFE + hold margin
                # (mission/agents/sortie.py cpa_filter): a pass 30 m to the side / above never holds
                w = V - np.stack([np.zeros_like(svy), svy, np.zeros_like(svy)], axis=1)
                ww = np.sum(w * w, axis=1)
                horizon = np.abs(svy) / a + sc.hold_reaction_s + 2.0
                tc = np.where(ww < 1e-9, 0.0, np.clip(-np.sum(d_vec * w, axis=1) / np.maximum(ww, 1e-9), 0.0, horizon))
                cpa = np.linalg.norm(d_vec + w * tc[:, None], axis=1)
                seen = cpa < r_run + sc.hold_margin_m + sc.lane_hold_slack_m
                short = np.where((toward > 0.05) & seen, limit + sc.lane_hold_slack_m - d, -np.inf)
                if collect is not None:
                    for k in np.where(short > 0)[0]:
                        collect.append((round(g.t(int(idx[k])), 1), tr.name, lane, round(float(d[k]), 1),
                                        round(float(limit[k]), 1)))
                k = int(np.argmax(short))
                if short[k] > 0 and (worst is None or short[k] > worst[0]):
                    worst = (float(short[k]), (tr.name, lane, round(g.t(int(idx[k])), 1),
                                               round(float(d[k]), 1), round(float(limit[k]), 1)))
        return worst

    def _radio_cuts(self, A, names, i_first, limit=10):
        """Radio scan (hop limit D46) of positions A ((T, N, 3) from grid index i_first, NaN =
        absent): at every second (even offsets from t0, as full_check always sampled) every
        airborne drone must reach the GCS antenna directly or through other airborne drones.
        Returns up to `limit` cut-offs [(t, [names])]."""
        g, plan = self.grid, self.plan
        hop = self.cfg["planner"]["hop_margin"] * self.sc.r_comm
        gcs = np.array(plan.gcs_xyz, float)
        air = (A[:, :, 2] > self.air) & ~np.isnan(A[:, :, 2])
        bad = []
        start = (g.i(self.t0) - i_first) % 2
        for ti in range(start, A.shape[0], 2):
            idx = np.where(air[ti])[0]
            if len(idx) == 0:
                continue
            P = A[ti, idx]
            reach = np.linalg.norm(P - gcs, axis=1) <= hop
            D = np.linalg.norm(P[:, None, :] - P[None, :, :], axis=2) <= hop
            seen = reach.copy()
            frontier = reach.copy()
            while frontier.any():
                new = D[frontier].any(axis=0) & ~seen
                seen |= new
                frontier = new
            if not seen.all():
                bad.append((round(g.t(i_first + ti), 1), [names[idx[k]] for k in np.where(~seen)[0]][:3]))
                if len(bad) >= limit:
                    break
        return bad

    def tracks_radio_cut(self, new, windows, skips, against):
        """T9-80: the radio check of full_check, run when a handover is placed: over the time
        span of its new flights, the working drones (with this job's windows / skips), the
        committed tracks `against` and the new flights. Returns the first cut-off (t, [names])
        or None (all connected, or the check is off)."""
        if not self.sc.track_radio or not new:
            return None
        lo, hi = min(tr.i0 for tr in new), max(tr.i1 for tr in new)
        W = self.workers(lo, hi, windows, skips)
        cols, names = [W], [f"slot{j}" for j in range(W.shape[1])]
        for o in list(against) + list(new):
            if o.i1 <= lo or o.i0 >= hi:
                continue
            cols.append(self._track_slice(o, lo, hi)[:, None, :])
            names.append(o.name)
        bad = self._radio_cuts(np.concatenate(cols, axis=1), names, lo, limit=1)
        return bad[0] if bad else None

    def check_tracks(self, new, windows, skips, against):
        """Worst distance of the new tracks to every working drone, to the committed tracks
        `against` and to each other. Returns (d, where)."""
        worst = (math.inf, None)
        for tr in new:
            others = self.workers(tr.i0, tr.i1, windows, skips)
            cols = [others]
            names = [f"slot{j}" for j in range(others.shape[1])]
            for o in list(against) + [x for x in new if x is not tr]:
                if o.i1 <= tr.i0 or o.i0 >= tr.i1:
                    continue
                cols.append(self._track_slice(o, tr.i0, tr.i1)[:, None, :])
                names.append(o.name)
            d, i, j = self._min_dist(tr, np.concatenate(cols, axis=1))
            if d < worst[0]:
                worst = (d, (tr.name, names[j] if j is not None else None, round(self.grid.t(tr.i0 + i), 1)
                             if i is not None else None))
        return worst

    # ----- the schedule ------------------------------------------------------------------------
    def end_need(self):
        """{(kind, pos): abs sim time until which the drone working there at the mission end must
        last (its trickle landing, T7r2's model, + reserve_s)}."""
        from mission.mission_plan import landing_model
        plan = self.plan
        order = plan.trickle_order
        land = landing_model(plan, self.cfg, self.params, order, lambda n: plan.pad_for(n, 2), self.pass_s)
        # T9-164 (b020: 8-10 drones per run over the cap, all of them the places' last holders): under
        # D63 the trickle starts only after the first wave (end_plan_wave_s), and a tired drone must
        # still have D63's reserve (end_plan_reserve_s) after landing. Plans made before carry none.
        sc = self.sc
        wave = sc.end_plan_wave_s
        res = sc.reserve_s if sc.end_plan_reserve_s is None else sc.end_plan_reserve_s
        L = land(self.end_t + wave)
        out = {}
        for n, t in L.items():
            kind, pos = plan.roles[n]
            out[(kind, pos)] = t + res
        return out

    def schedule(self, gap, n_spares, log=None, seed=0):
        """One schedule at cadence `gap` with the rotation spares {name: (kind, pad)} in
        n_spares. Returns (jobs, problems). problems == [] means it works."""
        sc, g, plan = self.sc, self.grid, self.plan
        positions = [("surveyor", i) for i in sorted(plan.lane_x)] + [("relay", k) for k in sorted(self.roster["relay"])]
        holder = {p: self.roster[p[0]][p[1]] for p in positions}
        t_off = dict(self.takeoff)
        self._t_off = t_off
        import random
        self._rng = random.Random(seed)
        self._seed = seed
        need = self.end_need()
        self.rescues = 0                      # T9-70 rescued handovers (statistics)
        # pads: who is parked where (from, to, name); take-off / landing operations
        occ = {p: [] for p in self.pads_all}
        ops = []
        climb_s = self.takeoff_climb_s()
        for n, t in self.takeoff.items():
            pad = tuple(plan.spawn_pads.get(n, plan.pads.get(n)))
            occ[pad].append([-math.inf, t + climb_s, n])
            ops.append((pad, *self.takeoff_op(t), n, "take-off"))
        for n in self.failure_spares:
            occ[tuple(plan.spawn_pads[n])].append([-math.inf, math.inf, n])
        pool = {}
        for n, (kind, pad) in n_spares.items():
            occ[tuple(pad)].append([-math.inf, math.inf, n])
            pool[n] = {"kind": kind, "pad": tuple(pad), "ready": -math.inf}
        jobs, tracks, windows, skips = [], [], [], []
        self._relay_air = []                  # [(launch, leave)] of the committed relay jobs (T9-24)

        def deadline(p):
            return self.deadline(p[0], p[1], t_off[holder[p]])

        def done(p):
            return t_off[holder[p]] + sc.cap_s >= need[p]

        def pad_clash(pad, a, b, who):
            for q, a2, b2, n2, _w in ops:
                if n2 != who and a < b2 and a2 < b and math.dist(pad, q) < plan.pad_sep_m - 1e-6:
                    return (q, a2, b2, n2)
            return None

        def pad_free(pad, a):
            return all(not (iv[1] > a) for iv in occ[pad])

        # The list scheduler (decision T9-4): walk forward in time (step_s); at each moment, once
        # waiting any longer would leave the pending deadlines (most urgent first, one `gap`
        # apart) unreachable - minus a lead: large in the first round, so the first reliefs come
        # early and their drones are back in time for its end; small later, so drones work
        # long - relieve the MOST URGENT position that CAN be relieved now (relays only near a
        # turn row, at least relay_gap_s apart; surveyors only on a straight part). Earlier
        # versions (a fixed cadence; always the most urgent at its own best time) left gaps
        # while the relays waited for their windows, and the rest bunched up.
        t = max(self.t0 + 10.0, self.busy_until)
        last_relay_h, last_h = -math.inf, -math.inf
        problems = []
        num = 0

        def due(q):
            # a relay can be relieved only near a turn row (the chain must be long enough for
            # 5), about once a pass, so it counts as due one pass earlier
            return deadline(q) - (self.pass_s if q[0] == "relay" and not sc.relay_beside else 0.0)

        # The FIRST round (decision T9-9): the formation's 13 handovers spread evenly between START
        # and the last formation deadline, most urgent first, each at the feasible moment nearest
        # its target. (Relieving as early as possible used up every fresh spare in the first five
        # minutes; as late as possible bunched them at the deadlines, which all fall within
        # ~150 s because the formation takes off within ~4 minutes.)
        hs = []                                       # (H, kind) of round 1's handovers so far

        # Bounded backtracking (decision T9-69): when a position finds no handover, the
        # previous handover is undone and tried again at another time (at least
        # round1_backtrack_jump_s from every time it already had), then the stuck position
        # again; at most round1_backtracks undos per schedule (0 = off: give up at once, as
        # before). A snapshot of the schedule state is kept before every commit. Later rounds
        # use the same snapshots (decision T9-79, later_backtracks).
        def snapshot():
            return (dict(holder), dict(t_off), {n: dict(v) for n, v in pool.items()},
                    {pd: [list(iv) for iv in ivs] for pd, ivs in occ.items()}, list(ops), list(tracks),
                    list(windows), list(skips), list(jobs), list(self._relay_air), list(hs), num, last_h,
                    last_relay_h)

        def restore(s):
            # (in place: the helper functions above and self._t_off hold these same objects)
            for obj, val in zip((holder, t_off, pool, occ), s[:4]):
                obj.clear()
                obj.update(val)
            for obj, val in zip((ops, tracks, windows, skips, jobs, self._relay_air, hs), s[4:11]):
                obj[:] = val
            return s[11], s[12], s[13]

        r1 = sorted((q for q in positions if not done(q)), key=due)
        r1 = self.round1_order(r1, sc.round1_far_first)
        if r1 and sc.round1_even:
            a_t = max(t, self.t0 + 10.0)
            b_t = due(r1[-1]) - sc.round1_end_margin_s
            n1 = len(r1)
            targets = {q: min(due(q) - 10.0, a_t + j * (b_t - a_t) / max(1, n1 - 1)) for j, q in enumerate(r1)}
            # search variants (seed > 0) move each target by up to +- round1_jitter_s: without it the
            # variants differed only in which already-ready spare went first, and all failed alike
            if seed and sc.round1_jitter_s > 0:
                targets = {q: min(due(q) - 10.0, v + self._rng.uniform(-sc.round1_jitter_s, sc.round1_jitter_s))
                           for q, v in targets.items()}

            def slot_ok(H, kind):
                return all(abs(H - h) >= (sc.relay_gap_s if kind == "relay" and k2 == "relay" else sc.min_gap_s)
                           for h, k2 in hs)

            def cands_for(q):
                lo = a_t
                hi = deadline(q) + sc.deadline_slack_s
                tg = min(max(targets[q], lo), hi)
                out = []
                k = 0.0
                while tg - k >= lo - 1e-9 or tg + k <= hi + 1e-9:
                    if tg + k <= hi + 1e-9:
                        out.append(tg + k)
                    if k > 0 and tg - k >= lo - 1e-9:
                        out.append(tg - k)
                    k += sc.step_s
                return lo, hi, out

            stack = []                      # per committed position: (state before it, its handover time)
            used_h = {}                     # position index -> handover times it already had (backtracking)
            budget = sc.round1_backtracks
            self.backtracks = 0
            j = 0
            while j < len(r1):
                q = r1[j]
                lo, hi, cands = cands_for(q)
                ok = None
                for H in cands:
                    if not slot_ok(H, q[0]):
                        continue
                    if any(abs(H - u) < sc.round1_backtrack_jump_s for u in used_h.get(j, ())):
                        continue
                    res = self.try_job(q, H, holder[q], pool, occ, ops, tracks, windows, skips, pad_clash, pad_free)
                    if getattr(self, "debug", False):
                        print("  try1", q, round(H, 1), getattr(self, "_why", ""), getattr(self, "_whys", ""))
                    if isinstance(res, dict):
                        ok = res
                        break
                if ok is None:
                    if budget > 0 and stack:
                        budget -= 1
                        self.backtracks += 1
                        used_h.pop(j, None)               # (this position starts afresh next time)
                        state, h_prev = stack.pop()
                        j -= 1
                        used_h.setdefault(j, []).append(h_prev)
                        num, last_h, last_relay_h = restore(state)
                        if log:
                            log(f"round 1: {q} stuck; undo {r1[j]} at {h_prev:.0f} s and try another time")
                        continue
                    problems.append(f"{q[0]} {q[1]}: no first-round handover between {lo:.0f} and {hi:.0f} s "
                                    f"(target {targets[q]:.0f}); last: {getattr(self, '_why', '')}")
                    break
                if budget > 0:
                    state = snapshot()
                num += 1
                h = self._commit(ok, q, num, holder, t_off, deadline, pool, occ, tracks, windows, skips, ops, jobs, log)
                if budget > 0:
                    stack.append((state, h))
                hs.append((h, q[0]))
                last_h = max(last_h, h)
                if q[0] == "relay":
                    last_relay_h = max(last_relay_h, h)
                j += 1
            t = last_h + sc.min_gap_s
            jobs.sort(key=lambda j: j.handover_t)
            for i, j in enumerate(jobs):
                j.num = i + 1
            num = len(jobs)
            if problems:
                self.last_tracks, self.last_windows, self.last_skips, self.last_ops = tracks, windows, skips, ops
                self.last_holder = holder
                return jobs, problems

        # Decision T9-79: later rounds may also undo handovers. Before every later commit the
        # schedule state is kept (snapshot); when a position goes late and the rescue finds
        # nothing, the LAST later handover is undone, banned at that time (it may come back
        # round1_backtrack_jump_s away, or another position takes that moment), and the walk
        # resumes at the undone time. At most later_backtracks undos (0 = off, as before).
        later_stack = []                    # (state before the commit, walk time, position, its H)
        later_ban = {}                      # position -> handover times it may not use again
        later_budget = sc.later_backtracks
        self.later_undos = 0

        def banned(q, H):
            return any(abs(H - u) < sc.round1_backtrack_jump_s for u in later_ban.get(q, ()))

        while True:
            todo = [q for q in positions if not done(q)]
            if not todo:
                break
            order = sorted(todo, key=due)
            late = [q for q in order if deadline(q) + sc.deadline_slack_s < t]
            if late and sc.rescue_window_s > 0:
                # Decision T9-70: before giving up on a position, look for a handover EARLIER than
                # the times the walk tried (the walk only moves forward, and it starts trying a
                # position only `late_lead_s` before its deadline, when the neighbouring lanes'
                # flights may fill that window - search m6d variant 3: lane 8 vs lane 7's spare).
                # Any time back to rescue_window_s before the deadline, latest first, with the
                # handover-gap rules checked against EVERY committed handover.
                q = late[0]
                hs_all = [(j.handover_t, j.kind) for j in jobs]
                H = deadline(q) + sc.deadline_slack_s
                ok = None
                while H >= max(self.t0 + 10.0, deadline(q) - sc.rescue_window_s) and ok is None:
                    if all(abs(H - h) >= (sc.relay_gap_s if q[0] == "relay" and k2 == "relay" else sc.min_gap_s)
                           for h, k2 in hs_all) and not banned(q, H):
                        res = self.try_job(q, H, holder[q], pool, occ, ops, tracks, windows, skips, pad_clash, pad_free)
                        if getattr(self, "debug", False):
                            print("  rescue", q, round(H, 1), getattr(self, "_why", ""), getattr(self, "_whys", ""))
                        if isinstance(res, dict):
                            ok = res
                    H -= sc.step_s
                if ok is not None:
                    state = snapshot() if later_budget > 0 else None
                    num += 1
                    self.rescues = getattr(self, "rescues", 0) + 1
                    h = self._commit(ok, q, num, holder, t_off, deadline, pool, occ, tracks, windows, skips, ops, jobs, log)
                    if state is not None:
                        later_stack.append((state, t, q, h))
                    last_h = max(last_h, h)
                    if q[0] == "relay":
                        last_relay_h = max(last_relay_h, h)
                    continue
            if late and later_budget > 0 and later_stack:
                later_budget -= 1
                self.later_undos += 1
                state, t_prev, q_prev, h_prev = later_stack.pop()
                num, last_h, last_relay_h = restore(state)
                later_ban.setdefault(q_prev, []).append(h_prev)
                t = t_prev
                if log:
                    log(f"later round: {late[0]} late; undo {q_prev} at {h_prev:.0f} s and walk on from {t:.0f} s")
                continue
            if late:
                q = late[0]
                problems.append(f"{q[0]} {q[1]}: not relieved by its deadline {deadline(q):.0f} s "
                                f"(+{sc.deadline_slack_s:.0f}); last: {getattr(self, '_why', '')}")
                break
            latest = min(d - j * gap for j, d in enumerate(due(q) for q in order))
            early = sc.early_first and any(holder[q] == self.roster[q[0]][q[1]] for q in positions)
            lead = sc.early_lead_s if early else sc.late_lead_s
            if t < latest - lead or t < last_h + sc.min_gap_s:
                t = max(t + sc.step_s, min(latest - lead, last_h + sc.min_gap_s)) \
                    if t < last_h + sc.min_gap_s else t + sc.step_s
                continue
            ok, p = None, None
            for q in order[:sc.cands_n]:
                if q[0] == "relay" and t < last_relay_h + sc.relay_gap_s:
                    continue
                if due(q) > due(order[0]) + sc.cand_window_s:
                    break                   # not urgent: relieving it now only wastes its drone
                if banned(q, t):
                    continue                # (T9-79: undone at this time before)
                res = self.try_job(q, t, holder[q], pool, occ, ops, tracks, windows, skips, pad_clash, pad_free)
                if getattr(self, "debug", False):
                    print("  try", q, round(t, 1), getattr(self, "_why", ""), getattr(self, "_whys", ""))
                if isinstance(res, dict):
                    ok, p = res, q
                    break
            if ok is None:
                t += sc.step_s
                continue
            state = snapshot() if later_budget > 0 else None
            t_was = t
            num += 1
            last_h = self._commit(ok, p, num, holder, t_off, deadline, pool, occ, tracks, windows, skips, ops, jobs, log)
            if state is not None:
                later_stack.append((state, t_was, p, last_h))
            if p[0] == "relay":
                last_relay_h = last_h
        if self.rescues:                    # (a rescued handover lies before later ones: renumber in time order)
            jobs.sort(key=lambda j: j.handover_t)
            for i, j in enumerate(jobs):
                j.num = i + 1
        self.last_tracks, self.last_windows, self.last_skips, self.last_ops = tracks, windows, skips, ops
        self.last_holder = holder
        return jobs, problems

    def schedule_design(self, rows, n_spares, scan=None, log=None):
        """D66 (T9 Review 11): a DESIGNED schedule. rows: the Developer's explicit handovers in time
        order, each {"pos": (kind, index), "H": handover time, optional "spare": drone name, optional
        "land_pad": the tired drone's landing pad (x, y)}. Each is
        built at exactly its time by try_job (every check of the planner: separation with the plan
        margin, radio, pads, geofence, lane hold, batteries) - no shifting, no search. Stops at the
        first row that cannot be built. Returns (jobs, problems, report): report["rows"] one entry per row
        (placed: spare, launch, land, pads, side; failed: the reason per candidate), report["left"]
        the positions whose last drone does not last to its end landing yet (with its deadline),
        report["pool"] when each spare is ready again.
        scan = ((kind, index), lo, hi, step): after the rows, which handover times in [lo, hi] could
        be built for that position now (report["scan"]: [(H, spare or None, reason)]) - a design aid
        for ONE next handover; nothing is committed."""
        sc, plan = self.sc, self.plan
        positions = [("surveyor", i) for i in sorted(plan.lane_x)] + [("relay", k) for k in sorted(self.roster["relay"])]
        holder = {p: self.roster[p[0]][p[1]] for p in positions}
        t_off = dict(self.takeoff)
        self._t_off = t_off
        import random
        self._rng = random.Random(0)
        self._seed = 0
        need = self.end_need()
        self.rescues = 0
        occ = {p: [] for p in self.pads_all}
        ops = []
        climb_s = self.takeoff_climb_s()
        for n, t in self.takeoff.items():
            pad = tuple(plan.spawn_pads.get(n, plan.pads.get(n)))
            occ[pad].append([-math.inf, t + climb_s, n])
            ops.append((pad, *self.takeoff_op(t), n, "take-off"))
        for n in self.failure_spares:
            occ[tuple(plan.spawn_pads[n])].append([-math.inf, math.inf, n])
        pool = {}
        for n, (kind, pad) in n_spares.items():
            occ[tuple(pad)].append([-math.inf, math.inf, n])
            pool[n] = {"kind": kind, "pad": tuple(pad), "ready": -math.inf}
        jobs, tracks, windows, skips = [], [], [], []
        self._relay_air = []

        def deadline(p):
            return self.deadline(p[0], p[1], t_off[holder[p]])

        def pad_clash(pad, a, b, who):
            for q, a2, b2, n2, _w in ops:
                if n2 != who and a < b2 and a2 < b and math.dist(pad, q) < plan.pad_sep_m - 1e-6:
                    return (q, a2, b2, n2)
            return None

        def pad_free(pad, a):
            return all(not (iv[1] > a) for iv in occ[pad])

        def attempt(p, H, spare=None, land_pad=None):
            if p[0] == "relay":
                # T9-167: the design keeps task 3's relay rule while it is built (full_check's relay_gap:
                # no two relay handovers within relay_gap_s) - before, a design found out only at the end
                near = [j.handover_t for j in jobs if j.kind == "relay" and abs(j.handover_t - H) < sc.relay_gap_s - 1e-6]
                if near:
                    return None, {"why": f"relay gap: {min(abs(h - H) for h in near):.0f} s from the relay handover "
                                         f"at {min(near, key=lambda h: abs(h - H)):.0f} s (needs {sc.relay_gap_s:.0f})",
                                  "per_spare": []}
            view = pool if spare is None else {n: s for n, s in pool.items() if n == spare}
            self._design_land_pad = tuple(float(c) for c in land_pad) if land_pad else None
            try:
                res = self.try_job(p, H, holder[p], view, occ, ops, tracks, windows, skips, pad_clash, pad_free)
            finally:
                self._design_land_pad = None
            if isinstance(res, dict):
                return res, None
            whys = list(getattr(self, "_whys", []) or [])
            seen, per = set(), []
            for w in whys:                             # (one line per different (spare, reason))
                key = tuple(map(str, w))
                if key not in seen and "side point outside the fence" not in " ".join(key):
                    seen.add(key)
                    per.append(list(key))
            return None, {"why": getattr(self, "_why", ""), "per_spare": per[:40]}

        report = {"rows": [], "left": [], "pool": {}, "complete": False}
        num, problems = 0, []
        for r in rows:
            p, H = tuple(r["pos"]), float(r["H"])
            dl = deadline(p)
            ok, why = attempt(p, H, r.get("spare"), r.get("land_pad"))
            if ok is None and r.get("snap"):
                # the designer's window: the nearest time within +-snap s of the designed one that
                # builds (the design file then gets that exact time; nothing is snapped at load)
                H0, step, k = H, float(r.get("snap_step", 3.0)), 1
                first_why = why
                while ok is None and k * step <= float(r["snap"]) + 1e-9:
                    for sgn in (1.0, -1.0):
                        H = H0 + sgn * k * step
                        ok, why = attempt(p, H, r.get("spare"), r.get("land_pad"))
                        if ok is not None:
                            break
                    k += 1
                if ok is None:
                    H, why = H0, first_why
            if ok is None:
                report["rows"].append({"pos": list(p), "H": H, "placed": False, "deadline": round(dl, 1), **why})
                problems.append(f"{p[0]} {p[1]} at {H:.0f} s: {why['why']}")
                break
            num += 1
            self._commit(ok, p, num, holder, t_off, deadline, pool, occ, tracks, windows, skips, ops, jobs, log)
            j = jobs[-1]
            report["rows"].append({"pos": list(p), "H": H, "placed": True, "num": num, "spare": j.spare, "tired": j.tired,
                                   "launch_t": round(j.launch_t, 1), "land_t": round(j.land_t, 1),
                                   "ready_t": round(j.ready_t, 1), "pad_from": list(j.pad_from),
                                   "land_pad": list(j.land_pad), "side_m": round(j.side_m, 1), "side_deg": j.side_deg,
                                   "deadline": round(dl, 1), "sep_m": round(float(ok.get("sep", 0.0)), 1)})
        for p in positions:
            last = t_off[holder[p]] + sc.cap_s
            if last < need[p]:
                report["left"].append({"pos": list(p), "holder": holder[p], "deadline": round(deadline(p), 1),
                                       "lasts_to": round(last, 1), "needs": round(need[p], 1)})
        report["pool"] = {n: (None if s["ready"] == -math.inf else round(s["ready"], 1)) for n, s in pool.items()}
        report["complete"] = not problems and not report["left"]
        if scan is not None and not problems:
            p, lo, hi, step = tuple(scan[0]), float(scan[1]), float(scan[2]), float(scan[3])
            out, H = [], lo
            while H <= hi + 1e-9:
                ok, why = attempt(p, H)
                out.append((H, ok["job"].spare if ok else None, "" if ok else why["why"]))
                H += step
            report["scan"] = {"pos": list(p), "deadline": round(deadline(p), 1), "times": out}
        self.last_tracks, self.last_windows, self.last_skips, self.last_ops = tracks, windows, skips, ops
        self.last_holder = holder
        if not problems and report["left"]:
            problems.append("not complete: " + ", ".join(f"{x['pos'][0]} {x['pos'][1]}" for x in report["left"])
                            + " still need a relief")
        return jobs, problems, report

    def rhythm_order(self):
        """D64 d: the rhythm's fixed order of the 13 positions - by the formation's first deadline
        (the Manager's sketch: R0, R1, R2, R3, S1, S0, S3, S2, S4 ... S8)."""
        positions = [("surveyor", i) for i in sorted(self.plan.lane_x)] + [("relay", k) for k in sorted(self.roster["relay"])]
        holder = {p: self.roster[p[0]][p[1]] for p in positions}
        return sorted(positions, key=lambda p: (self.deadline(p[0], p[1], self.takeoff[holder[p]]), p))

    def schedule_rhythm(self, G, t1, n_spares, order=None, shifts=None, log=None):
        """D64 d (T9 Review 9 item 4): the fixed-rhythm timetable. Handover k at t1 + k x G for the
        next position of `order` (default rhythm_order(); a position whose drone already lasts to
        the end is skipped without using a slot), its spare the first ready one; each handover goes
        through try_job (every check of the search, real geometry, measured timings) and may move by
        the local `shifts` (s; default swaps.rhythm_shifts_s: 0, +-2 ... +-10) - spares and pads as
        try_job chooses them. Stops at the first handover that cannot be placed. Returns (jobs,
        problems) like schedule(); problems == [] means complete."""
        sc, plan = self.sc, self.plan
        positions = [("surveyor", i) for i in sorted(plan.lane_x)] + [("relay", k) for k in sorted(self.roster["relay"])]
        holder = {p: self.roster[p[0]][p[1]] for p in positions}
        t_off = dict(self.takeoff)
        self._t_off = t_off
        import random
        self._rng = random.Random(0)
        self._seed = 0
        need = self.end_need()
        self.rescues = 0
        occ = {p: [] for p in self.pads_all}
        ops = []
        climb_s = self.takeoff_climb_s()
        for n, t in self.takeoff.items():
            pad = tuple(plan.spawn_pads.get(n, plan.pads.get(n)))
            occ[pad].append([-math.inf, t + climb_s, n])
            ops.append((pad, *self.takeoff_op(t), n, "take-off"))
        for n in self.failure_spares:
            occ[tuple(plan.spawn_pads[n])].append([-math.inf, math.inf, n])
        pool = {}
        for n, (kind, pad) in n_spares.items():
            occ[tuple(pad)].append([-math.inf, math.inf, n])
            pool[n] = {"kind": kind, "pad": tuple(pad), "ready": -math.inf}
        jobs, tracks, windows, skips = [], [], [], []
        self._relay_air = []

        def deadline(p):
            return self.deadline(p[0], p[1], t_off[holder[p]])

        def done(p):
            return t_off[holder[p]] + sc.cap_s >= need[p]

        def pad_clash(pad, a, b, who):
            for q, a2, b2, n2, _w in ops:
                if n2 != who and a < b2 and a2 < b and math.dist(pad, q) < plan.pad_sep_m - 1e-6:
                    return (q, a2, b2, n2)
            return None

        def pad_free(pad, a):
            return all(not (iv[1] > a) for iv in occ[pad])

        order = list(order or self.rhythm_order())
        shifts = list(shifts if shifts is not None else sc.rhythm_shifts)
        max_shift = max(map(abs, shifts)) if shifts else 0.0
        # T9-145 (rhythm_a: 0 of 765 complete, 84 % stopped at the 3rd or 5th handover although its
        # drone's deadline was 300-500 s away): two more LOCAL adjustments. (1) A position that
        # cannot be placed on its beat WAITS (at most swaps.rhythm_defer_max waiting at once) and
        # the beat goes to the next position in the order; a waiting position is tried first on
        # every later beat, most urgent first. (2) When nothing fits a beat it stays EMPTY (at most
        # swaps.rhythm_empty_beats in a row). Both 0: the strict rhythm (stop at the first miss).
        defer_max, empty_max = int(sc.rhythm_defer_max), int(sc.rhythm_empty_beats)
        pending, why_of = [], {}
        problems, num, slot, k, empty_run = [], 0, 0, 0, 0
        self.rhythm_stats = {"deferred": 0, "empty": 0}

        carry = []                               # (a position that missed an EMPTY beat: first on the next)

        def next_in_order():
            nonlocal k
            if carry:
                return carry.pop()
            for _ in range(len(order)):
                q = order[k % len(order)]
                k += 1
                if not done(q) and q not in pending:
                    return q
            return None

        def place(p, H):
            why = []
            for s in shifts:
                res = self.try_job(p, H + s, holder[p], pool, occ, ops, tracks, windows, skips, pad_clash, pad_free)
                if isinstance(res, dict):
                    return res
                why.append(getattr(self, "_why", ""))
            common = max(set(why), key=why.count) if why else ""
            # (a waiting position ends on "too late"; keep the reason of its FIRST miss, the real one)
            first = why_of.get(p, "").split(" | first miss: ")[-1]
            why_of[p] = common if not first or first == common else f"{common} | first miss: {first}"
            return None

        def miss(p, H, n_slot):
            return (f"{p[0]} {p[1]}: no handover at slot {n_slot} ({H:.0f} s +- {max_shift:.0f} s; "
                    f"deadline {deadline(p):.0f} s); most often: {why_of.get(p, '')}")

        while any(not done(p) for p in positions):
            H = t1 + slot * G
            slot += 1
            if H > self.end_t:
                p = pending[0] if pending else next(q for q in positions if not done(q))
                problems.append(f"{p[0]} {p[1]}: the rhythm reaches the mission end ({self.end_t:.0f} s) with it "
                                f"still needing a relief (slot {slot}, {H:.0f} s)")
                break
            late = [q for q in pending if deadline(q) < H - max_shift]
            if late:                             # a waiting position ran out of battery time
                problems.append(miss(late[0], H, slot) + " (waited past its deadline)")
                break
            placed = None
            for p in sorted(pending, key=deadline):
                ok = place(p, H)
                if ok is not None:
                    placed = (p, ok)
                    pending.remove(p)
                    break
            overflow = None
            while placed is None:
                p = next_in_order()
                if p is None:
                    break
                ok = place(p, H)
                if ok is not None:
                    placed = (p, ok)
                    break
                if len(pending) >= defer_max:
                    overflow = p                 # (no waiting place left for it)
                    break
                pending.append(p)
                self.rhythm_stats["deferred"] += 1
            if placed is None:
                if empty_run >= empty_max:
                    problems.append(miss(overflow or min(pending, key=deadline), H, slot))
                    break
                if overflow is not None:
                    carry.append(overflow)
                empty_run += 1
                self.rhythm_stats["empty"] += 1
                continue
            empty_run = 0
            num += 1
            self._commit(placed[1], placed[0], num, holder, t_off, deadline, pool, occ, tracks, windows, skips, ops, jobs, log)
        self.last_tracks, self.last_windows, self.last_skips, self.last_ops = tracks, windows, skips, ops
        self.last_holder = holder
        return jobs, problems

    def round1_order(self, r1, far_first):
        """The first round's order (decision T9-68): the `far_first` east-most surveyor lanes
        move to the front (most urgent first among them), the rest keep their order. The
        east-most lane, last by urgency, failed ~60 % of the + 5 / + 6 m search variants: by
        then 10 of the 11 fresh spares are used, its trip is the longest and its tired drone
        crosses every lane on the way home. 0: most urgent first (as before)."""
        if far_first <= 0:
            return list(r1)
        lanes = sorted((q for q in r1 if q[0] == "surveyor"), key=lambda q: -self.plan.lane_x[q[1]])
        front = [q for q in r1 if q in lanes[:far_first]]
        return front + [q for q in r1 if q not in front]

    def _commit(self, ok, p, num, holder, t_off, deadline, pool, occ, tracks, windows, skips, ops, jobs, log):
        """Record an accepted handover: the job, its flights, the pads, the spare pool. Returns
        its handover time."""
        climb_s = self.takeoff_climb_s()
        job = ok["job"]
        job.num = num
        job.tired_takeoff_t = t_off[holder[p]]
        job.tired_deadline_t = deadline(p)
        jobs.append(job)
        tracks += ok["tracks"]
        windows += ok["windows"]
        skips += ok["skips"]
        ops += ok["ops"]
        # the pads: the spare leaves its pad; the tired drone parks on its landing pad
        sp, tired = job.spare, job.tired
        if job.kind == "relay":
            self._relay_air.append((job.launch_t, job.leave_t))
        for iv in occ[job.pad_from]:
            if iv[2] == sp and iv[1] == math.inf:
                iv[1] = job.launch_t + climb_s
        occ[job.land_pad].append([job.gate_t, math.inf, tired])
        del pool[sp]
        pool[tired] = {"kind": p[0], "pad": job.land_pad, "ready": job.ready_t}
        holder[p] = sp
        t_off[sp] = job.launch_t
        job.spare_deadline_t = deadline(p)
        if log:
            log(f"job {num}: {p} H={job.handover_t:.0f} spare {sp} launch {job.launch_t:.0f} tired {tired} "
                f"lands {job.land_t:.0f} ({ok['sep']:.1f} m)")
        return job.handover_t

    def try_job(self, p, H, tired, pool, occ, ops, tracks, windows, skips, pad_clash, pad_free):
        self._tired_off = self._t_off.get(tired, -math.inf)
        """Try one handover of position p at time H. Returns {"job", "tracks", ...} or a number
        of seconds to move H on by (or None: try H + 2 s)."""
        sc, g, plan = self.sc, self.grid, self.plan
        kind, pos = p
        if kind == "relay" and sc.end_plan_relays_by_end and H > self.end_t:
            # T9-164: D63 b - no relay swap after the mission end (b020: rev2_ne's jobs 30-32 were
            # planned after it, never flown, and those three relays ran flat in every run)
            self._why = f"D63: no relay handover after the mission end ({self.end_t:.0f} s)"
            return 1.0e6
        cands = sorted((n for n, s in pool.items() if s["kind"] == kind or sc.any_kind), key=lambda n: (pool[n]["ready"], n))
        if self._seed:                       # (variants: spares that are ready either way in any order)
            ready = [n for n in cands if pool[n]["ready"] < H - 400.0]
            rest = [n for n in cands if n not in ready]
            self._rng.shuffle(ready)
            cands = ready + rest
        if not cands:
            self._why = f"no {kind} spare"
            return 30.0
        climb_s = self.takeoff_climb_s()
        delays = [sc.trail_m / sc.v, -sc.trail_m / sc.v] if kind == "surveyor" else [0.0]
        sides = [0.0]
        if kind == "surveyor" and (sc.all_beside or pos == self.side_lane()):
            delays, sides = [0.0], self.side_offsets(pos)    # beside, not behind (T9-3, T9-6)
        # T9-166: a lane spare may also lock on at the second point (beside or behind)
        ldx = sc.ride_lock_dx if kind == "surveyor" else [0.0]
        wbs = sc.ride_wait_back if kind == "surveyor" else [0.0]          # (T9-168)
        tries = [(d, sd, 0.0, l, w) for w in wbs for l in ldx for d in delays for sd in sides]
        if kind == "relay" and sc.relay_beside:
            # T9 Rev 2: either side; T9-73: then (if set) the side point turned toward the next relay
            tries = [(0.0, sd, a, 0.0, 0.0) for a in sc.relay_side_angles for sd in (sc.relay_side_m, -sc.relay_side_m)]
        self._whys = []
        all_whys = []                          # T9-76: every (spare, reason) over ALL tries
        for delay, side, side_deg, lock_dx, wait_back in tries:
            self._lock_dx = lock_dx                # (T9-166: read by spare_surveyor_track)
            self._wait_back = wait_back            # (T9-168)
            all_whys.extend(self._whys)
            self._whys = []
            if kind == "surveyor" and not side:
                down_t = H - sc.handover_s - (sc.out_alt - sc.alt) / sc.descent - sc.settle
                t_safe = H + (sc.safe_z - sc.alt) / sc.climb + 2.0
                # the straight part of a pass: the spare stays trail_m (+-8) from the worker from
                # its descent until the tired drone is above safe_z
                ok = True
                t = down_t - 2.0
                while t <= t_safe:
                    if abs(self.line.y(t) - self.line.y(t - delay)) < sc.trail_m - 8.0:
                        ok = False
                        break
                    t += 1.0
                if not ok:
                    self._why = "not a straight part"
                    continue
            elif kind == "relay" and sc.relay_beside:
                pass                                  # (beside: no 5th relay, no long-chain window)
            elif kind == "relay":
                down_t = H - sc.handover_s - (sc.out_alt - sc.alt) / sc.descent - sc.settle
                leave_t = H + (sc.leave_z - sc.alt) / sc.climb
                # (5 relays must fit from the join to the old relay's leave, +- relay_span_margin_s;
                # was +-5 s: with ~35 s needed inside a ~40 s window per pass, only ~5 s of each
                # pass qualified and relay jobs failed on "chain too short" - Review 1 search)
                a, b = g.i(down_t - sc.relay_span_margin_s), g.i(leave_t + sc.relay_span_margin_s)
                ks = sorted(list(self.roster["relay"]) + [pos + 0.5])
                r5 = self.rel[len(ks)][max(0, a):b]
                west = np.stack([np.full(len(r5), plan.x_near), self.ly[max(0, a):b]], axis=1)[:, None, :]
                pts = np.concatenate([r5, west], axis=1)               # the relays + the line's west end
                gaps = np.linalg.norm(np.diff(pts, axis=1), axis=2)
                if gaps.size and float(gaps.min()) < sc.relay_room_m:
                    self._why = f"chain too short for 5 ({float(gaps.min()):.1f} m)"
                    return 4.0
            for sp in cands:
                pad = pool[sp]["pad"]
                builds = self._build(p, H, delay, sp, tired, pad, pool[sp]["ready"], occ, ops, pad_clash, pad_free, side, side_deg)
                # (diagnostics only: a relay try's tag carries the side and angle, e.g. "22@-90")
                tag = sp[-2:]
                if kind == "relay":
                    tag = "%s@%s%.0f" % (sp[-2:], "+" if side >= 0 else "-", side_deg)
                if builds is None:
                    self._whys.append((tag, self._why))
                    continue
                # (T9-72: one build per landing option, least new pad time first; the next option
                # is tried only while the clash involves the tired drone's flight home)
                for job, new, op_new, win, sk in builds:
                    # T9-78 (plain bug): the side point was fence-checked only up to the slide; the
                    # slide (side point -> place, ~12 s) could leave the fence and only full_check
                    # at the END saw it (rev2_m4d gap 50 seed 25: all 31 handovers placed, then
                    # "geofence" -4.5 m). Check every new flight here, as full_check does.
                    fd = self.tracks_fence_depth(new)
                    if fd is not None and fd[0] < sc.track_fence_m:
                        self._why = f"track outside the fence ({fd[0]:.1f} m, {fd[1]})"
                        if fd[1] == tired:
                            continue
                        break
                    la = self.tracks_lane_ahead(new) if sc.lane_rule == "strip" else None
                    if la is not None:
                        self._why = f"in a lane ahead of its surveyor ({la[0]:.1f} m, {la[1]})"
                        break
                    lh = self.tracks_lane_hold(new)
                    if lh is not None:
                        self._why = f"would wake a surveyor's hold ({lh[0]:.1f} m short, {lh[1]})"
                        break
                    d, where = self.check_tracks(new, windows + win, skips + sk, tracks)
                    if d < sc.r_safe + sc.margin_m:
                        self._why = f"separation {d:.1f} m {where}"
                        if where is not None and tired in tuple(where)[:2]:
                            continue
                        break
                    # relay windows change where the relays are: the committed tracks must still be
                    # clear of them
                    if win:
                        for tr in tracks:
                            if tr.i1 <= win[0][1] or tr.i0 >= win[0][3]:
                                continue
                            d2, w2 = self.check_tracks([tr], windows + win, skips + sk, [])
                            if d2 < sc.r_safe + sc.margin_m:
                                d = d2
                                break
                        if d < sc.r_safe + sc.margin_m:
                            self._why = f"relay window vs committed {d:.1f} m"
                            break
                    # T9-80 (as T9-78 for the fence): the radio check of the END, here, so a plan
                    # with every handover placed does not fail on it (search rev2_m4f gap 50 seed
                    # 106: all 33 handovers placed, then "checks fail: radio")
                    cut = self.tracks_radio_cut(new, windows + win, skips + sk, tracks)
                    if cut is not None:
                        self._why = f"radio cut-off at {cut[0]} s {cut[1]}"
                        if tired in cut[1]:
                            continue
                        break
                    return {"job": job, "tracks": new, "ops": op_new, "windows": win, "skips": sk, "sep": d}
                self._whys.append((tag, self._why))
        all_whys.extend(self._whys)
        # T9-76 (diagnostics only, the choice is unchanged): report the NEAREST miss over all
        # tries, not the reason of the last (side, angle) tried - with relay side angles the last
        # try is the 60-degree point, which is often outside the fence, and that hid the real reason.
        self._whys = all_whys
        if all_whys:
            self._why = nearest_miss([w for _s, w in all_whys], self._why)
        return None

    def side_lane(self):
        """The lane whose spare comes in beside it instead of behind it (lane 0: the last relay
        is always on lane 0's west / centre side, finding 2). None: every lane trails."""
        return 0 if self.sc.lane0_side else None

    def side_offsets(self, lane):
        """Half a lane spacing to either side (lane 0: east only - the last relay is west of it;
        the east-most lane: west only - the fence)."""
        xs = sorted(self.plan.lane_x.values())
        i = xs.index(self.plan.lane_x[lane])
        out = []
        if i + 1 < len(xs):
            out.append((xs[i + 1] - xs[i]) / 2.0)
        if i > 0:
            out.append(-(xs[i] - xs[i - 1]) / 2.0)
        return out

    def side_offset(self, lane):
        """Half a lane spacing toward the next lane (east for lane 0)."""
        xs = sorted(self.plan.lane_x.values())
        i = xs.index(self.plan.lane_x[lane])
        nb = xs[i + 1] if i + 1 < len(xs) else xs[i - 1]
        return (nb - xs[i]) / 2.0

    def _build(self, p, H, delay, sp, tired, pad, ready, occ, ops, pad_clash, pad_free, side=0.0, side_deg=0.0):
        """The spare's and the tired drone's flights for one handover, its launch time and
        landing pad. None if the spare cannot make it or no pad is free."""
        sc, g, plan = self.sc, self.grid, self.plan
        kind, pos = p
        climb_s = self.takeoff_climb_s()
        if kind == "surveyor":
            down_t = H - sc.handover_s - (sc.out_alt - sc.alt) / sc.descent - sc.settle
            want = down_t - sc.launch_slack_s
            # The arrival time is a step function of the launch time (a spare joins its lane only
            # when the worker's path comes past it, about once a pass) that never goes down when
            # the launch is later: binary search for the LATEST launch that is in time.
            def build(Lx):
                try:
                    return self.spare_surveyor_track(sp, pos, pad, Lx, H, delay, side)
                except PlanError:
                    return None, {"arrive_t": None}
            lo_L = want - 450.0
            hi_L = want - self.takeoff_climb_s() - 10.0
            best = None
            for _ in range(11):
                mid = 0.5 * (lo_L + hi_L)
                tr_i, info_i = build(mid)
                arr = info_i["arrive_t"]
                if arr is not None and arr <= want + 1e-6:
                    best = (mid, tr_i, info_i)
                    lo_L = mid
                else:
                    hi_L = mid
                if hi_L - lo_L < 1.0:
                    break
            if best is None:
                self._why = "spare cannot be in place in time"
                return None
            if best[2]["arrive_t"] < want - sc.max_wait_s:
                self._why = "spare would wait too long"
                return None
            L, tr, info = best
        else:
            T_down = (sc.out_alt - sc.alt) / sc.descent + sc.settle
            join_t = H - sc.handover_s - T_down
            # to the gate, then along the path (about its length at cruise): planned with slack
            ty = track_y(pad, plan.track_m)
            T1 = start_stop_time(abs(ty - pad[1]), sc.v, sc.start_a, sc.a)
            T2 = start_stop_time(math.dist((pad[0], ty), (self.gate_x, ty)), sc.v, sc.start_a, sc.a)
            i = g.i(join_t)
            if sc.relay_beside:
                place = self.relay_side_xy(i, pos, 1.0 if side >= 0 else -1.0, side_deg)
                # the side point must stay relay_side_fence_m inside the fence from the descent
                # to the slide (else the other side is tried)
                fence = getattr(plan, "fence", None)
                if fence is not None:
                    for tt in np.arange(join_t - 5.0, self.relay_slide_t(H) + 1e-6, 2.0):
                        qx, qy = self.relay_side_xy(g.i(tt), pos, 1.0 if side >= 0 else -1.0, side_deg)
                        if fence.depth(float(qx), float(qy)) < sc.relay_fence_m:
                            self._why = "relay side point outside the fence"
                            return None
            else:
                place = self.relay_place(max(0, i), pos + 0.5, insert_key=pos + 0.5)
            along = math.dist((self.gate_x, ty), place) * 1.3 / sc.v + 10.0
            L = join_t - sc.launch_slack_s - along - T2 - T1 - climb_s
            tr, info = self.spare_relay_track(sp, pos, pad, L, H, side, side_deg)
            # T9-105: the launch above is an estimate (path length x 1.3). The last relay's side
            # point moves with the line's west end, so the spare chases it and the estimate was
            # often short ("relay spare late" at every usable side: trace runs/t9loop/why/lb_s2.txt).
            # Launch earlier by the lateness (+ the slack) and rebuild, a few times; never before
            # the spare is ready (that check follows).
            for _ in range(int(sc.relay_late_retries)):
                late = info["arrive_t"] - join_t
                if late <= 0 or not math.isfinite(late):
                    break
                L2 = L - late - sc.launch_slack_s
                if L2 < ready + 1.0 or L2 < self.busy_until or L2 < self.grid.t0:
                    break
                L = L2
                tr, info = self.spare_relay_track(sp, pos, pad, L, H, side, side_deg)
            if info["arrive_t"] > join_t:
                self._why = "relay spare late"
                return None
        if L < ready + 1.0 or L < self.busy_until or L < self.grid.t0:
            # (diagnostics only, T9-115: say WHICH limit - a spare that is ready (-inf) but would
            # have to launch inside the formation's own take-off window printed "-inf > 259")
            if L < ready + 1.0:
                self._why = f"spare {sp} not ready ({ready:.0f} > {L:.0f})"
            else:
                self._why = (f"spare {sp} launch {L:.0f} s before the formation's take-offs end "
                             f"({max(self.busy_until, self.grid.t0):.0f} s)")
            return None
        if kind == "relay" and not sc.relay_beside and \
                any(L < b + 1.0 and a < info["leave_t"] + 1.0 for a, b in getattr(self, "_relay_air", [])):
            # decision T9-24 (insertion only: T9-65 lifts it for the beside handover): one relay job in the air at a time (as the GCS does at run time, T9-20)
            self._why = "another relay job in the air"
            return None
        # The pad area is the bottleneck (about 54 s of pad time per handover): every take-off
        # and landing is placed where it adds the LEAST new busy time, i.e. paired with an
        # operation on a pad >= 24 m away whenever possible (decision T9-5).
        def added(a_, b_):
            iv = sorted((max(a2, a_), min(b2, b_)) for _q, a2, b2, _n, _w in ops if a2 < b_ and b2 > a_)
            cov, cur = 0.0, None
            for x0, x1 in iv:
                if cur is None or x0 > cur[1]:
                    if cur:
                        cov += cur[1] - cur[0]
                    cur = [x0, x1]
                else:
                    cur[1] = max(cur[1], x1)
            if cur:
                cov += cur[1] - cur[0]
            return (b_ - a_) - cov

        L_want = L
        best_L = None
        k = 0.0
        while k <= sc.max_early_s + 1e-9:
            Lc = L_want - k
            k += 2.0
            if Lc < ready + 1.0 or Lc < self.busy_until:
                break
            if pad_clash(pad, *self.takeoff_op(Lc), sp) is not None:
                continue
            cost = added(*self.takeoff_op(Lc)) + 0.05 * (L_want - Lc)   # (waiting costs battery)
            if best_L is None or cost < best_L[0] - 1e-9:
                best_L = (cost, Lc)
            if cost <= 0.05 * (L_want - Lc) + 1e-9:
                break                                   # fully paired: no better one
        if best_L is None:
            self._why = "take-off slot"
            return None
        if best_L[1] != L:
            L = best_L[1]
            if kind == "surveyor":
                tr, info = self.spare_surveyor_track(sp, pos, pad, L, H, delay, side)
            else:
                tr, info = self.spare_relay_track(sp, pos, pad, L, H, side, side_deg)
        op_off = (tuple(pad), *self.takeoff_op(L), sp, "take-off")
        if kind == "relay" and not sc.relay_beside and \
                any(L < b + 1.0 and a < info["leave_t"] + 1.0 for a, b in getattr(self, "_relay_air", [])):
            self._why = "another relay job in the air"           # (T9-24, after the take-off slot moved L)
            return None
        # the tired drone's landing pad and gate wait: free from its gate time on, no clash while
        # it lands (its own spare's take-off counted), least new busy time
        prefer = sorted(self.pads_all, key=lambda q: (abs(q[1]) < 6.0, -q[0], abs(q[1])))
        lands = []
        self._last_L, self._last_op_off = L, op_off
        ops_plus = ops + [op_off]
        want_pad = getattr(self, "_design_land_pad", None)       # (D66: a designed schedule may fix the landing pad)
        for wait in sc.gate_waits:
            for q in prefer:
                if q == tuple(pad) or not pad_free(q, H):
                    continue
                if want_pad is not None and math.dist(q, want_pad) > 0.1:
                    continue
                if kind == "surveyor":
                    ttr, tinfo = self.tired_surveyor_track(tired, pos, H, q, wait)
                else:
                    ttr, tinfo = self.tired_relay_track(tired, pos, H, q, info["leave_t"], wait)
                if not pad_free(q, tinfo["gate_t"]):
                    continue
                # (the pad is occupied only while the drone is low: low_t -> land_t, Review 1 item 1)
                if pad_clash(q, self.land_op_from(tinfo), tinfo["land_t"], tired) is not None:
                    continue
                if math.dist(q, pad) < plan.pad_sep_m and self.land_op_from(tinfo) < op_off[2] and tinfo["land_t"] > op_off[1]:
                    continue                          # (its own spare's take-off)
                iv = sorted((max(a2, self.land_op_from(tinfo)), min(b2, tinfo["land_t"])) for _q, a2, b2, _n, _w in ops_plus
                            if a2 < tinfo["land_t"] and b2 > self.land_op_from(tinfo))
                cov, cur = 0.0, None
                for x0, x1 in iv:
                    if cur is None or x0 > cur[1]:
                        if cur:
                            cov += cur[1] - cur[0]
                        cur = [x0, x1]
                    else:
                        cur[1] = max(cur[1], x1)
                if cur:
                    cov += cur[1] - cur[0]
                cost = (tinfo["land_t"] - self.land_op_from(tinfo) - cov) + 0.2 * wait
                lands.append((cost, len(lands), q, ttr, tinfo))
        if not lands:
            self._why = "no landing pad"
            return None
        lands.sort(key=lambda c: (c[0], c[1]))
        # the tired drone's REAL trip home for this handover (deadlines use the worst one); as
        # before, the BEST option decides (options only differ in pad and gate wait)
        if lands[0][4]["land_t"] + sc.home_extra_s - self._tired_off > sc.cap_s - sc.reserve_s:
            self._why = "tired drone would land too late"
            return None
        lands = [c[2:] for c in lands if c[4]["land_t"] + sc.home_extra_s - self._tired_off <= sc.cap_s - sc.reserve_s]
        if sc.end_plan_home_by_end:
            # T9-164: a clean end - every tired drone is down before the mission end, so D63's first
            # wave is (almost) empty and the formation's trickle starts at once (b020: the swaps
            # still in progress at the end made the first wave 300-362 s, and the places' last
            # drones ran flat waiting for it)
            lands = [c for c in lands if c[2]["land_t"] + sc.home_extra_s <= self.end_t]
            if not lands:
                self._why = f"T9-164: the tired drone would land after the mission end ({self.end_t:.0f} s)"
                return None
        # T9-72: the best `land_options` (pad, gate wait) choices, one build each; 1 = as before
        return [self._land_build(p, H, delay, side, sp, tired, pad, tr, info, q, ttr, tinfo, side_deg)
                for q, ttr, tinfo in lands[:max(1, sc.land_options)]]

    def _land_build(self, p, H, delay, side, sp, tired, pad, tr, info, q, ttr, tinfo, side_deg=0.0):
        """One build of a job whose tired drone lands on pad q (T9-72): (job, [spare flight,
        tired flight], pad operations, relay windows, skips). L comes from the spare's take-off op."""
        sc, g = self.sc, self.grid
        kind, pos = p
        L = self._last_L
        op_off = self._last_op_off
        i_h = g.i(H)
        slot = self.slot_index(kind, pos)
        close_t = info["close_t"]
        job = Job(num=0, kind=kind, pos=pos, spare=sp, tired=tired, pad_from=tuple(pad), launch_t=L, handover_t=H,
                  delay_s=delay, side_m=side, side_deg=side_deg, arrive_t=info["arrive_t"], down_t=info["down_t"], leave_t=info.get("leave_t", H),
                  ride_t=info.get("ride_t", 0.0), lock_dx_m=info.get("lock_dx_m", 0.0),
                  wait_back_m=info.get("wait_back_m", 0.0),
                  close_t=close_t, land_pad=tuple(q), gate_t=tinfo["gate_t"], land_t=tinfo["land_t"],
                  info={"gate_wait_s": tinfo["approach_t"] - tinfo["gate_t"], "down_t": tinfo["down_t"],
                        "low_t": tinfo["low_t"]},
                  ready_t=tinfo["land_t"] + sc.home_extra_s + sc.swap_s)      # (timing feedback: home_extra_s)
        ops_new = [op_off, (tuple(q), self.land_op_from(tinfo), tinfo["land_t"], tired, "landing")]
        self._note_low(tired, self.land_op_from(tinfo), tinfo)
        # (the slot stops standing in for the working drone where the tired drone's own flight
        # starts - one sample after i_h when H falls between samples: before, the relay was
        # missing for one sample and the model showed a 106 m hop)
        skips = [(slot, ttr.i0, g.i(close_t) + 1)]
        win = []
        if kind == "relay" and not sc.relay_beside:
            win = [(pos, g.i(info["down_t"]), i_h, g.i(info["leave_t"]))]
        return job, [tr, ttr], ops_new, win, skips

    # ----- re-building a finished schedule (independent check) ---------------------------------------
    def verify(self, jobs):
        """Rebuild every flight of a finished schedule from its recorded times (launch, handover,
        side/delay, pads, gate wait) - no search - and run full_check() on it. Used by the unit
        tests and by run.py on a cached schedule. Returns full_check()'s dict, plus "deadlines"
        (every drone relieved by its deadline + slack) and "coverage" (every position always held)."""
        sc, g = self.sc, self.grid
        tracks, windows, skips, ops = [], [], [], []
        climb_s = self.takeoff_climb_s()
        late = []
        for j in sorted(jobs, key=lambda j: j.handover_t):
            j = j if isinstance(j, Job) else Job(**j)
            if j.kind == "surveyor":
                tr, info = self.spare_surveyor_track(j.spare, j.pos, tuple(j.pad_from), j.launch_t, j.handover_t,
                                                     j.delay_s, j.side_m, j.lock_dx_m, j.wait_back_m)
                ttr, tinfo = self.tired_surveyor_track(j.tired, j.pos, j.handover_t, tuple(j.land_pad),
                                                       (j.info or {}).get("gate_wait_s", 0.0))
            else:
                tr, info = self.spare_relay_track(j.spare, j.pos, tuple(j.pad_from), j.launch_t, j.handover_t, j.side_m,
                                                    j.side_deg)
                ttr, tinfo = self.tired_relay_track(j.tired, j.pos, j.handover_t, tuple(j.land_pad), info["leave_t"],
                                                    (j.info or {}).get("gate_wait_s", 0.0))
                if not sc.relay_beside:
                    windows.append((j.pos, g.i(info["down_t"]), g.i(j.handover_t), g.i(info["leave_t"])))
            tracks += [tr, ttr]
            skips.append((self.slot_index(j.kind, j.pos), ttr.i0, g.i(info["close_t"]) + 1))
            ops += [(tuple(j.pad_from), *self.takeoff_op(j.launch_t), j.spare, "take-off"),
                    (tuple(j.land_pad), self.land_op_from(tinfo), tinfo["land_t"], j.tired, "landing")]
            self._note_low(j.tired, self.land_op_from(tinfo), tinfo)
            if j.handover_t > j.tired_deadline_t + sc.deadline_slack_s + 1e-6 or \
                    tinfo["land_t"] + sc.home_extra_s - j.tired_takeoff_t > sc.cap_s - sc.reserve_s + 1e-6:
                late.append((j.num, j.tired))
        for n, t in self.takeoff.items():
            pad = tuple(self.plan.spawn_pads.get(n, self.plan.pads.get(n)))
            ops.append((pad, *self.takeoff_op(t), n, "take-off"))
        self.last_tracks, self.last_windows, self.last_skips, self.last_ops = tracks, windows, skips, ops
        out = self.full_check(jobs)
        out["deadlines"] = {"pass": not late, "late": late[:10]}
        # every position always held: each job's tired drone is the previous holder of that position
        holder = {("surveyor", i): n for i, n in self.roster["surveyor"].items()}
        holder.update({("relay", k): n for k, n in self.roster["relay"].items()})
        bad = []
        for j in sorted(jobs, key=lambda j: j.handover_t):
            if holder[(j.kind, j.pos)] != j.tired:
                bad.append((j.num, j.kind, j.pos))
            holder[(j.kind, j.pos)] = j.spare
        out["coverage"] = {"pass": not bad, "wrong_holder": bad}
        return out

    # ----- the whole schedule's checks ------------------------------------------------------------
    def full_check(self, jobs):
        """Every check of task 3 on the finished schedule (planner's model):
          separation  every airborne pair >= R_SAFE (+ sep_margin_m reported) at every sample
          radio       every airborne drone has a path to the GCS (hops <= hop limit) at every sample
          pads        no two pad operations at once on pads < 24 m apart (an operation = a drone
                      airborne below R_SAFE + 1 m over its pad, Review 1 item 1)
          pad_use     the apron busy (any such operation) <= pad_use_max in every 5-minute window
          battery     every sortie <= cap; every drone leaves its post by its deadline
          coverage    every lane and relay place always has a working drone (by construction)
        Returns {name: {pass, ...}}."""
        sc, g, plan = self.sc, self.grid, self.plan
        tracks, windows, skips, ops = self.last_tracks, self.last_windows, self.last_skips, self.last_ops
        i0, i1 = g.i(self.t0), g.n
        W = self.workers(i0, i1, windows, skips)
        cols = [W]
        names = [f"slot{j}" for j in range(W.shape[1])]
        for tr in tracks:
            cols.append(self._track_slice(tr, i0, i1)[:, None, :])
            names.append(f"{tr.name}:{tr.what}")
        A = np.concatenate(cols, axis=1)                  # (T, N, 3)
        T, N, _ = A.shape
        air = (A[:, :, 2] > self.air) & ~np.isnan(A[:, :, 2])
        worst = (math.inf, None)
        for i in range(N):
            d = np.linalg.norm(A[:, i + 1:, :] - A[:, i:i + 1, :], axis=2)
            ok = air[:, i:i + 1] & air[:, i + 1:]
            d = np.where(ok & ~np.isnan(d), d, np.inf)
            if d.size:
                k = int(np.argmin(d))
                ti, j = divmod(k, d.shape[1])
                if d[ti, j] < worst[0]:
                    worst = (float(d[ti, j]), (names[i], names[i + 1 + j], round(g.t(i0 + ti), 1)))
        out = {"separation": {"pass": worst[0] >= sc.r_safe, "min_m": round(worst[0], 2), "where": worst[1],
                              "planned_margin_ok": worst[0] >= sc.r_safe + sc.margin_m - 1e-6}}
        # radio: hop limit (D46) between any two airborne drones or a drone and the GCS antenna
        hop = self.cfg["planner"]["hop_margin"] * sc.r_comm
        bad = self._radio_cuts(A, names, i0, limit=10)
        out["radio"] = {"pass": not bad, "cut_off": bad, "hop_limit_m": hop}
        # pads
        clashes = []
        for a in range(len(ops)):
            for b in range(a + 1, len(ops)):
                p1, a1, b1, n1, w1 = ops[a]
                p2, a2, b2, n2, w2 = ops[b]
                if n1 != n2 and a1 < b2 and a2 < b1 and math.dist(p1, p2) < plan.pad_sep_m - 1e-6:
                    clashes.append((n1, w1, n2, w2, round(max(a1, a2), 1)))
        out["pads"] = {"pass": not clashes, "clashes": clashes[:10], "operations": len(ops)}
        # pad use per 5-minute window (sliding, 10 s steps), from the first spare take-off on
        # T9-167: pad USE counts only the low part of each operation (D51, Review 1 item 1); the
        # pairing rule above keeps the operations as booked (with column_ops: the whole column)
        busy = sorted(self.low_interval(a, b, _n, _w) for _p, a, b, _n, _w in ops)
        t_lo = min((j.launch_t for j in jobs), default=self.t0)
        t_hi = max((j.land_t for j in jobs), default=self.t0)
        Wn = sc.pad_window_s
        worst_use = (0.0, None)
        t = t_lo
        while t + Wn <= t_hi + 1e-6 or t == t_lo:
            iv = [(max(a, t), min(b, t + Wn)) for a, b in busy if a < t + Wn and b > t]
            iv.sort()
            tot, cur = 0.0, None
            for a, b in iv:
                if cur is None or a > cur[1]:
                    if cur:
                        tot += cur[1] - cur[0]
                    cur = [a, b]
                else:
                    cur[1] = max(cur[1], b)
            if cur:
                tot += cur[1] - cur[0]
            if tot / Wn > worst_use[0]:
                worst_use = (tot / Wn, round(t, 1))
            t += 10.0
        out["pad_use"] = {"pass": worst_use[0] <= sc.pad_use_max + 1e-9, "max": round(worst_use[0], 3),
                          "window_from": worst_use[1], "limit": sc.pad_use_max}
        # battery: each planned sortie (take-off -> landing) <= cap
        long_ = []
        launch = {n: t for n, t in self.takeoff.items()}
        for j in jobs:
            t_off = j.tired_takeoff_t
            if j.land_t - t_off > sc.cap_s:
                long_.append((j.tired, round(j.land_t - t_off, 1)))
            # the task's deadline uses the drone's OWN trip home: it must land by take-off + cap -
            # reserve_s (the scheduler's worst-case deadline + deadline_slack_s is only a search rule)
            if j.land_t - t_off > sc.cap_s - sc.reserve_s + 1e-6:
                long_.append((j.tired, "left after its deadline (own trip home)"))
        out["battery"] = {"pass": not long_, "too_long": long_,
                          "longest_s": round(max((j.land_t - j.tired_takeoff_t for j in jobs), default=0.0), 1),
                          "cap_s": sc.cap_s}
        # geofence (decision T9-22): every planned flight inside the corridor / forest polygon
        # (dry run 7: a relieved relay's straight line to the corridor exit clipped the corner)
        worst_f = (math.inf, None)
        fence = getattr(plan, "fence", None)
        if fence is not None:
            for tr in tracks:
                for k in range(0, len(tr.xyz), 2):
                    x, y, z = tr.xyz[k]
                    if z > self.air:
                        dpt = fence.depth(float(x), float(y))
                        if dpt < worst_f[0]:
                            worst_f = (dpt, (tr.name, round(g.t(tr.i0 + k), 1)))
        # (-0.5 m allowed: the relay places are interpolated between every other sample in the model;
        # the real drones' fence guard keeps them >= respace_fence_m inside)
        out["geofence"] = {"pass": worst_f[0] >= -0.5, "min_depth_m": round(worst_f[0], 2), "where": worst_f[1]}
        if sc.lane_ahead_m is not None and sc.lane_rule == "strip":   # (T9-99; only when the rule is on)
            la = self.tracks_lane_ahead(tracks)
            out["lane_ahead"] = {"pass": la is None, "closest_m": None if la is None else round(la[0], 1),
                                 "where": None if la is None else la[1], "clear_m": sc.lane_ahead_m}
        if sc.lane_rule == "hold":                       # (T9-109; reported only when the rule is on)
            lh = self.tracks_lane_hold(tracks)
            out["lane_hold"] = {"pass": lh is None, "short_m": None if lh is None else round(lh[0], 1),
                                "where": None if lh is None else lh[1], "slack_m": sc.lane_hold_slack_m}
        air = sorted((j.launch_t, j.leave_t) for j in jobs if j.kind == "relay")
        overl = [(round(a[1], 1), round(b[0], 1)) for a, b in zip(air, air[1:]) if b[0] < a[1] + 1.0 - 1e-6]
        out["relay_air"] = {"pass": not overl or sc.relay_beside, "overlaps": overl[:5],
                            "rule": "off (beside, T9-65)" if sc.relay_beside else "one relay job in the air (T9-24)"}
        rel = sorted(j.handover_t for j in jobs if j.kind == "relay")     # (T9-167: in time order - a design's rows need not be)
        gaps = [b - a for a, b in zip(rel, rel[1:])]
        out["relay_gap"] = {"pass": all(x >= sc.relay_gap_s - 1e-6 for x in gaps),
                            "min_s": round(min(gaps), 1) if gaps else None}
        return out


# ---------------------------------------------------------------------------
# The whole in-flight swap plan
# ---------------------------------------------------------------------------
@dataclass
class SwapSchedule:
    jobs: list
    spares: dict              # rotation spares {name: (kind, pad)}
    failure_spares: list
    fleet: int
    gap_s: float
    checks: dict
    end_t: float
    t0: float
    tried: list = field(default_factory=list)

    def table(self):
        rows = [f"In-flight swap schedule (sim s): fleet {self.fleet} = 13 working + {len(self.spares)} rotation "
                f"spares ({sum(1 for k, _p in self.spares.values() if k == 'surveyor')} surveyor, "
                f"{sum(1 for k, _p in self.spares.values() if k == 'relay')} relay) + {len(self.failure_spares)} "
                f"failure spare; {len(self.jobs)} handovers, one every {self.gap_s:.0f} s or more; START {self.t0:.0f}, "
                f"planned end {self.end_t:.0f}.",
                f"{'#':>3} {'position':<11}{'spare':<26}{'off':>6}{'in place':>9}{'handover':>9}{'tired':<26}"
                f"{'its sortie':>11}{'lands':>7}  pad        ready"]
        for j in self.jobs:
            name = f"{j.kind[0].upper()}{j.pos}" + (" beside" if j.side_m else (" behind" if j.delay_s > 0 else
                                                                               (" ahead" if j.delay_s < 0 else "")))
            rows.append(f"{j.num:>3} {name:<11}{j.spare:<26}{j.launch_t:6.0f}{j.arrive_t:9.0f}{j.handover_t:9.0f} "
                        f"{j.tired:<26}{j.land_t - j.tired_takeoff_t:10.0f}s{j.land_t:7.0f}  "
                        f"({j.land_pad[0]:.0f},{j.land_pad[1]:.0f}) {j.ready_t:6.0f}")
        for k, v in self.checks.items():
            rows.append(f"check {k}: {'PASS' if v.get('pass') else 'FAIL'} "
                        + ", ".join(f"{a}={b}" for a, b in v.items() if a != "pass"))
        return "\n".join(rows)

    def ok(self):
        return all(v.get("pass") for v in self.checks.values())


def plan_swaps(plan, cfg, params, manifest, t_start, takeoff=None, t0=None, log=None, kinds=None):
    """The in-flight swap schedule with the FEWEST rotation spares (task 3). plan: the T7r2
    MissionPlan of the formation (13 drones + the failure spare). manifest: the kit's, with the
    rotation spares after the formation's drones (they stay parked on their spawn pads until
    their first job). kinds: optional fixed {"relay": nR, "surveyor": nS}; otherwise every
    combination is tried from the smallest fleet up. Raises PlanError when nothing works."""
    from mission.mission_plan import _kit_grid
    m = cfg["mission"]
    tl = plan.sorties["timeline"]
    takeoff = takeoff or {n: t_start + t for n, t in tl["s1"]["takeoff_rel"].items()}
    t0 = t0 if t0 is not None else t_start + tl["s1"]["start_rel"]
    sw = cfg.get("swaps", {})
    end_t = float(m["last_marker_s"]) + float(sw.get("plan_end_cycles", m.get("lab_end_cycles", 1))) * tl["cycle_s"]
    roster = {"surveyor": {}, "relay": {}}
    for n, (k, i) in plan.roles.items():
        roster[k][i] = n
    used = set(plan.roles) | set(plan.spares)
    rot = [v for v in manifest["vehicles"] if v["name"] not in used]
    grid = _kit_grid(manifest) if len(manifest["vehicles"]) >= 6 else list(plan.pads.values())
    busy = max(takeoff.values()) + float(sw.get("after_launch_s", 30.0))
    gaps = [float(x) for x in sw.get("gaps_s", [70, 65, 60, 55, 50, 45, 40])]
    max_r = int(sw.get("max_relay_spares", 3))
    if kinds:
        combos = [(kinds["relay"], kinds["surveyor"])]
    else:
        combos = sorted(((r, s) for r in range(1, max_r + 1) for s in range(1, len(rot) - r + 1)),
                        key=lambda c: (c[0] + c[1], c[0]))
    tried = []
    sp = None
    for nr, ns in combos:
        if nr + ns > len(rot):
            continue
        spares = {v["name"]: ("relay" if j < nr else "surveyor", tuple(float(c) for c in v["spawn"]["enu"][:2]))
                  for j, v in enumerate(rot[:nr + ns])}
        if sp is None:
            sp = SwapPlanner(plan, cfg, params, roster, takeoff, spares, t0, end_t, grid, busy_until=busy,
                             failure_spares=plan.spares)
        for gap in gaps:
            jobs, problems = sp.schedule(gap, spares)
            if problems:
                tried.append((nr, ns, gap, problems[0][:160]))
                if log:
                    log(f"swap plan: {nr} relay + {ns} surveyor spares, one handover per {gap:.0f} s: {problems[0][:160]}")
                continue
            checks = sp.full_check(jobs)
            ok = all(v["pass"] for v in checks.values())
            tried.append((nr, ns, gap, "OK" if ok else "checks: " + ",".join(k for k, v in checks.items() if not v["pass"])))
            if log:
                log(f"swap plan: {nr} relay + {ns} surveyor spares, one handover per {gap:.0f} s: "
                    + ("OK" if ok else "checks fail " + str({k: v for k, v in checks.items() if not v["pass"]})[:300]))
            if ok:
                sched = SwapSchedule(jobs=jobs, spares=spares, failure_spares=list(plan.spares),
                                     fleet=len(plan.roles) + len(spares) + len(plan.spares), gap_s=gap, checks=checks,
                                     end_t=end_t, t0=t0, tried=tried)
                sched.planner = sp
                return sched
    raise PlanError("no in-flight swap schedule found with up to "
                    f"{len(rot)} rotation spares: " + "; ".join(f"{a}R+{b}S gap {c:.0f}: {d}" for a, b, c, d in tried[-6:]))


# ---------------------------------------------------------------------------
# The planner as the mission program uses it (search in parallel, cache the result)
# ---------------------------------------------------------------------------
def _attempt(args):
    """One schedule attempt in a worker process: (n_spares, gap, seed) -> (ok, jobs rows, info)."""
    cfg, params, manifest, t_start, n_sp, gap, seed = args
    from mission.mission_plan import _kit_grid, plan_mission
    plan = plan_mission(cfg, params, manifest)
    tl = plan.sorties["timeline"]
    takeoff = {n: t_start + t for n, t in tl["s1"]["takeoff_rel"].items()}
    t0 = t_start + tl["s1"]["start_rel"]
    sw = cfg.get("swaps", {})
    end_t = float(cfg["mission"]["last_marker_s"]) + float(sw.get("plan_end_cycles", 1)) * tl["cycle_s"]
    roster = {"surveyor": {}, "relay": {}}
    for n, (k, i) in plan.roles.items():
        roster[k][i] = n
    used = set(plan.roles)
    rot = [v for v in manifest["vehicles"] if v["name"] in plan.spares] + \
        [v for v in manifest["vehicles"] if v["name"] not in used and v["name"] not in plan.spares]
    rot = rot[:n_sp]
    spares = {v["name"]: ("surveyor", tuple(float(c) for c in v["spawn"]["enu"][:2])) for v in rot}
    sp = SwapPlanner(plan, cfg, params, roster, takeoff, spares, t0, end_t, _kit_grid(manifest),
                     busy_until=max(takeoff.values()) + float(sw.get("after_launch_s", 30.0)), failure_spares=[])
    jobs, problems = sp.schedule(gap, spares, seed=seed)
    if problems:
        part = {"jobs": [j.row() for j in jobs], "spares": {n: list(p) for n, (_k, p) in spares.items()},
                "checks": {"complete": {"pass": False, "problem": problems[0][:300]}}, "t0": t0, "end_t": end_t,
                "takeoff": takeoff, "partial": True}
        return False, n_sp, gap, seed, problems[0][:200], part
    checks = sp.full_check(jobs)
    ok = all(v["pass"] for v in checks.values())
    return ok, n_sp, gap, seed, ("OK" if ok else {k: v for k, v in checks.items() if not v["pass"]}), \
        {"jobs": [j.row() for j in jobs], "spares": {n: list(p) for n, (_k, p) in spares.items()}, "checks": checks,
         "t0": t0, "end_t": end_t, "takeoff": takeoff}


def _attempt_rhythm(args):
    """D64 d: one fixed-rhythm attempt (G, t1, n_spares) built like _attempt; returns the same tuple."""
    cfg, params, manifest, t_start, n_sp, G, t1 = args
    from mission.mission_plan import _kit_grid, plan_mission
    plan = plan_mission(cfg, params, manifest)
    tl = plan.sorties["timeline"]
    takeoff = {n: t_start + t for n, t in tl["s1"]["takeoff_rel"].items()}
    t0 = t_start + tl["s1"]["start_rel"]
    sw = cfg.get("swaps", {})
    end_t = float(cfg["mission"]["last_marker_s"]) + float(sw.get("plan_end_cycles", 1)) * tl["cycle_s"]
    roster = {"surveyor": {}, "relay": {}}
    for n, (k, i) in plan.roles.items():
        roster[k][i] = n
    used = set(plan.roles)
    rot = [v for v in manifest["vehicles"] if v["name"] in plan.spares] + \
        [v for v in manifest["vehicles"] if v["name"] not in used and v["name"] not in plan.spares]
    rot = rot[:n_sp]
    spares = {v["name"]: ("surveyor", tuple(float(c) for c in v["spawn"]["enu"][:2])) for v in rot}
    sp = SwapPlanner(plan, cfg, params, roster, takeoff, spares, t0, end_t, _kit_grid(manifest),
                     busy_until=max(takeoff.values()) + float(sw.get("after_launch_s", 30.0)), failure_spares=[])
    jobs, problems = sp.schedule_rhythm(G, t1, spares)
    base = {"jobs": [j.row() for j in jobs], "spares": {n: list(p) for n, (_k, p) in spares.items()}, "t0": t0,
            "end_t": end_t, "takeoff": takeoff, "rhythm": dict({"G": G, "t1": t1, "order": [list(p) for p in sp.rhythm_order()],
                               "shifts_s": list(sp.sc.rhythm_shifts), "defer_max": sp.sc.rhythm_defer_max,
                               "empty_beats": sp.sc.rhythm_empty_beats}, **getattr(sp, "rhythm_stats", {}))}
    if problems:
        return False, n_sp, G, t1, problems[0][:300], dict(base, partial=True,
                                                            checks={"complete": {"pass": False, "problem": problems[0][:300]}})
    checks = sp.full_check(jobs)
    ok = all(v["pass"] for v in checks.values())
    return ok, n_sp, G, t1, ("OK" if ok else {k: v for k, v in checks.items() if not v["pass"]}), dict(base, checks=checks)


def plan_swap_mission(cfg, params, manifest, t_start=0.0, log=print, processes=None, cache_dir=None):
    """The T9 swap schedule for this manifest (task §3): tries every fleet size from the smallest
    (swaps.min_spares) up, several handover rates and variants, in parallel, and keeps the
    SMALLEST fleet that gives a complete schedule passing every check. Cached on disk (the
    search takes minutes) under a key made from everything it depends on. Returns a
    SwapSchedule; raises PlanError if nothing works."""
    import hashlib
    import json
    import os
    from multiprocessing import get_context
    sw = cfg.get("swaps", {})
    key_src = json.dumps([cfg.get("swaps"), cfg["mission"], cfg["planner"], cfg["speed_mps"], cfg["accel_mps2"],
                          params, [v["name"] for v in manifest["vehicles"]], manifest["gcs"], t_start], sort_keys=True,
                         default=str)
    key = hashlib.sha1(key_src.encode()).hexdigest()[:16]
    if sw.get("schedule_file"):                       # a saved schedule (tests, or a fixed plan)
        data = json.load(open(sw["schedule_file"]))
        log(f"swap plan: from {sw['schedule_file']}" + (" (PARTIAL: for testing only)" if data.get("partial") else ""))
        data, renamed = rename_schedule(data, manifest)
        if renamed:
            log(f"swap plan: drone names mapped by spawn pad (T9-98): {renamed}")
        m = schedule_margin(sw["schedule_file"], data)
        if m is not None and m != sw.get("sep_margin_m"):
            # T9-83: the run's take-off / landing column checks use the margin the schedule was
            # PLANNED with (dry batch b004: plan + 4 m, run + 6 m -> every landing waited).
            log(f"swap plan: run-time sep_margin_m {sw.get('sep_margin_m')} -> {m} (the schedule's own margin, T9-83)")
            cfg["swaps"]["sep_margin_m"] = m
        rs = schedule_ride_slack(data)
        if rs != float(sw.get("ride_slack_s", 0.0)):
            log(f"swap plan: ride_slack_s {sw.get('ride_slack_s')} -> {rs} (the schedule's own, T9-111)")
            cfg["swaps"]["ride_slack_s"] = rs
        if float(data.get("climb_mps") or cfg["mission"]["climb_mps"]) != float(sw.get("climb_mps") or cfg["mission"]["climb_mps"]):
            log(f"swap plan: swaps.climb_mps -> {data.get('climb_mps')} (the schedule's own, D64 a; none = the mission's)")
            cfg["swaps"]["climb_mps"] = data.get("climb_mps")
        if float(data.get("swap_s") or cfg["mission"]["swap_s"]) != float(sw.get("swap_s") or cfg["mission"]["swap_s"]):
            log(f"swap plan: swaps.swap_s -> {data.get('swap_s')} (the schedule's own, D64 b; none = the mission's)")
            cfg["swaps"]["swap_s"] = data.get("swap_s")
        he, co = schedule_home_extra(data), bool(data.get("column_ops", False))
        tm = sw.get("timing") or {}
        if he != float(tm.get("home_extra_s", 0.0)) or co != bool(tm.get("column_ops", False)):
            log(f"swap plan: timing.home_extra_s -> {he}, column_ops -> {co} (the schedule's own, timing feedback)")
            cfg["swaps"]["timing"] = dict(tm, home_extra_s=he, column_ops=co)
        ep = schedule_end_plan(data)
        if ep != end_plan_record(cfg):
            log(f"swap plan: swaps.end.plan -> {ep} (the schedule's own, T9-164)")
            cfg["swaps"]["end"] = dict(cfg["swaps"].get("end") or {}, plan=ep)
        if data.get("takeoff_overhead_s") != sw.get("takeoff_overhead_s"):
            log(f"swap plan: takeoff_overhead_s {sw.get('takeoff_overhead_s')} -> {data.get('takeoff_overhead_s')} "
                f"(the schedule's own, T9-112; none = the mission's)")
            cfg["swaps"]["takeoff_overhead_s"] = data.get("takeoff_overhead_s")
        sched = _schedule_from(data, cfg, params, manifest)
        if (sw.get("live") or {}).get("enabled"):
            # D67: the live planner's reference = this plan's flights, rebuilt as verify() builds them
            from mission.live_plan import Reference
            sched.reference = Reference(data, cfg, params, manifest)
            log(f"swap plan: live planner ON, reference rebuilt in {sched.reference.build_s} s "
                f"({len(sched.reference.tracks)} tracks)")
        return sched
    path = os.path.join(cache_dir, f"swap_plan_{key}.json") if cache_dir else None
    if path and os.path.exists(path):
        data = json.load(open(path))
        log(f"swap plan: cached {path}")
        return _schedule_from(data, cfg, params, manifest)
    from mission.mission_plan import plan_mission
    plan = plan_mission(cfg, params, manifest)
    n_max = len(manifest["vehicles"]) - len(plan.roles)
    sizes = [n for n in range(int(sw.get("min_spares", 6)), n_max + 1)]
    gaps = [float(g) for g in sw.get("gaps_s", [40, 45, 50, 55])]
    seeds = [int(s) for s in sw.get("seeds", [0])]
    best, partial = None, None
    tried = []
    with get_context("fork").Pool(processes or max(1, (os.cpu_count() or 2) - 1)) as pool:
        for n in sizes:
            args = [(cfg, params, manifest, t_start, n, g, s) for g in gaps for s in seeds]
            for ok, n_sp, gap, seed, why, data in pool.imap_unordered(_attempt, args):
                tried.append((n_sp, gap, seed, why if isinstance(why, str) else "checks"))
                log(f"swap plan: {n_sp} spares, one handover per >= {gap:.0f} s, variant {seed}: "
                    + (why if isinstance(why, str) else "checks fail " + str(why)[:300]))
                if ok and (best is None or (gap, -seed) > (best[1], -best[2])):
                    best = (n_sp, gap, seed, data)
                if data is not None and data.get("partial") and \
                        (partial is None or len(data["jobs"]) > len(partial[3]["jobs"])):
                    partial = (n_sp, gap, seed, data)
            if best is not None:
                break
    if best is None and sw.get("allow_partial") and partial is not None:
        best = partial
        log(f"swap plan: NO complete schedule; using the best PARTIAL one for testing ({len(partial[3]['jobs'])} "
            f"handovers, {partial[0]} spares): {partial[3]['checks']['complete']['problem']}")
    if best is None:
        raise PlanError("no in-flight swap schedule found: " + "; ".join(f"{a} spares gap {b:.0f} v{c}: {d}"
                                                                       for a, b, c, d in tried[-8:]))
    n_sp, gap, seed, data = best
    data.update(n_spares=n_sp, gap_s=gap, seed=seed, tried=tried,
                ride_slack_s=float(sw.get("ride_slack_s", 0.0)),            # (T9-111)
                home_extra_s=float((sw.get("timing") or {}).get("home_extra_s", 0.0)),   # (timing feedback)
                swap_s=float(sw.get("swap_s") or cfg["mission"]["swap_s"]),            # (D64 b)
                climb_mps=float(sw.get("climb_mps") or cfg["mission"]["climb_mps"]),    # (D64 a)
                column_ops=bool((sw.get("timing") or {}).get("column_ops", False)),
                takeoff_overhead_s=sw.get("takeoff_overhead_s"),             # (T9-112)
                end_plan=end_plan_record(cfg))                                # (T9-164)
    if path:
        os.makedirs(cache_dir, exist_ok=True)
        with open(path, "w") as f:
            json.dump(data, f, indent=1, default=str)
    return _schedule_from(data, cfg, params, manifest)


def schedule_ride_slack(data):
    """T9-111: the ride slack (s) a saved schedule was planned with: its own `ride_slack_s`, else 0
    (schedules made before T9-111 have no wait at the exit; their jobs carry no ride_t)."""
    v = data.get("ride_slack_s")
    return float(v) if v is not None else 0.0


def schedule_home_extra(data):
    """Timing feedback (owner, 29 Nov): the extra trip-home time (s) a saved schedule was planned
    with; schedules made before have none (0)."""
    v = data.get("home_extra_s")
    return float(v) if v is not None else 0.0


def schedule_end_plan(data):
    """T9-164: the end-of-mission assumptions a saved schedule was planned with (swaps.end.plan);
    schedules made before have none: no first wave, swaps.reserve_s, relay reliefs after the end allowed."""
    v = data.get("end_plan") or {}
    return {"wave_s": float(v.get("wave_s", 0.0)), "reserve_s": v.get("reserve_s"),
            "relays_by_end": bool(v.get("relays_by_end", False)),
            "home_by_end": bool(v.get("home_by_end", False))}


def end_plan_record(cfg):
    """... and what a new schedule records (from swaps.end.plan)."""
    ep = ((cfg.get("swaps") or {}).get("end") or {}).get("plan") or {}
    return {"wave_s": float(ep.get("wave_s", 0.0)), "reserve_s": ep.get("reserve_s"),
            "relays_by_end": bool(ep.get("relays_by_end", False)),
            "home_by_end": bool(ep.get("home_by_end", False))}


def _with_end_plan(cfg, data):
    """cfg with swaps.end.plan set to the schedule's own (T9-164)."""
    sw = dict(cfg.get("swaps", {}))
    sw["end"] = dict(sw.get("end") or {}, plan=schedule_end_plan(data))
    return dict(cfg, swaps=sw)


def schedule_margin(path, data):
    """T9-83: the separation margin (R_SAFE + this) a saved schedule was planned with: its own
    "sep_margin_m" if recorded, else the one in the search's search_args.json beside it (the
    searches before T9-83 recorded it only there). None if neither exists."""
    import json
    import os
    if data.get("sep_margin_m") is not None:
        return float(data["sep_margin_m"])
    args = os.path.join(os.path.dirname(os.path.abspath(path)), "search_args.json")
    if os.path.exists(args):
        m = (json.load(open(args)).get("swaps") or {}).get("sep_margin_m")
        return None if m is None else float(m)
    return None


def verify_saved(data, cfg, params, manifest):
    """T9-81: the independent check of a saved schedule (search output): a fresh planner built
    exactly as _attempt builds it rebuilds every flight from the recorded times (no search) and
    runs every check (SwapPlanner.verify). Returns verify()'s dict."""
    sp, jobs = saved_planner(data, cfg, params, manifest)
    return sp.verify(jobs)


def saved_planner(data, cfg, params, manifest):
    """(planner, jobs) for a saved schedule, built as verify_saved builds it. After
    planner.verify(jobs) the planner holds every rebuilt flight (last_tracks, sorted by handover
    time, [spare, tired] per job) - the live planner's reference (D67, mission/live_plan.py)."""
    from mission.mission_plan import _kit_grid, plan_mission
    # T9-111: rebuilt with the ride slack it was PLANNED with (none recorded: made before, 0)
    cfg = dict(cfg, swaps=dict(cfg.get("swaps", {}), ride_slack_s=schedule_ride_slack(data),
                               timing=dict((cfg.get("swaps", {}).get("timing") or {}),
                                           home_extra_s=schedule_home_extra(data),
                                           column_ops=bool(data.get("column_ops", False))),
                               swap_s=data.get("swap_s"),                          # (D64 b: none = the mission's)
                               climb_mps=data.get("climb_mps"),                    # (D64 a: none = the mission's)
                               takeoff_overhead_s=data.get("takeoff_overhead_s")))    # (T9-112: none = the mission's)
    cfg = _with_end_plan(cfg, data)                                                       # (T9-164)
    plan = plan_mission(cfg, params, manifest)
    sw = cfg.get("swaps", {})
    roster = {"surveyor": {}, "relay": {}}
    for n, (k, i) in plan.roles.items():
        roster[k][i] = n
    takeoff = {n: float(t) for n, t in data["takeoff"].items()}
    spares = {n: ("surveyor", tuple(p)) for n, p in data["spares"].items()}
    sp = SwapPlanner(plan, cfg, params, roster, takeoff, spares, float(data["t0"]), float(data["end_t"]),
                     _kit_grid(manifest), busy_until=max(takeoff.values()) + float(sw.get("after_launch_s", 30.0)),
                     failure_spares=[])
    jobs = []
    for r in data["jobs"]:
        r = dict(r)
        r["pad_from"] = tuple(r["pad_from"])
        r["land_pad"] = tuple(r["land_pad"])
        jobs.append(Job(**r))
    return sp, jobs


def rename_schedule(data, manifest):
    """T9-98: a saved schedule names the drones of the fleet it was PLANNED for (searches and dry
    runs use mission.tools.t6a_dry_run.kit_manifest: ardupilot_iris_gimbal_<i>); the simulator's
    drones may be called otherwise (the lab drone: lab_iris_gimbal_nocam_<i>). Every drone is
    mapped to the real drone on the SAME spawn pad (the kit places pads by index, uavsim/site.py,
    and kit_manifest copies that). Returns (data, {old: new}) - unchanged when every name is
    already in the manifest. Raises if a planned drone's pad has no real drone (wrong fleet)."""
    import json
    import re
    real = {v["name"]: tuple(round(c, 1) for c in v["spawn"]["enu"][:2]) for v in manifest["vehicles"]}
    text = json.dumps(data)
    planned = set(re.findall(r"ardupilot_iris_gimbal_\d+\b", text))
    if not planned or planned <= set(real):
        return data, {}
    from mission.tools.t6a_dry_run import kit_manifest
    src = {v["name"]: tuple(round(c, 1) for c in v["spawn"]["enu"][:2])
           for v in kit_manifest(len(manifest["vehicles"]))["vehicles"]}
    by_pad = {p: n for n, p in real.items()}
    mapping = {}
    for n in sorted(planned):
        pad = src.get(n)
        if pad is None or pad not in by_pad:
            raise ValueError(f"schedule drone {n} (pad {pad}) has no drone on that pad in this fleet")
        mapping[n] = by_pad[pad]
    # every mention, also inside texts (checks, notes): whole names only (_1 never matches _12)
    text = re.sub(r"ardupilot_iris_gimbal_\d+\b", lambda m: mapping.get(m.group(0), m.group(0)), text)
    return json.loads(text), mapping


def _schedule_from(data, cfg, params, manifest):
    from mission.mission_plan import plan_mission
    plan = plan_mission(cfg, params, manifest)
    jobs = []
    for r in data["jobs"]:
        r = dict(r)
        r["pad_from"] = tuple(r["pad_from"])
        r["land_pad"] = tuple(r["land_pad"])
        jobs.append(Job(**r))
    spares = {n: ("any", tuple(p)) for n, p in data["spares"].items()}
    sched = SwapSchedule(jobs=jobs, spares=spares, failure_spares=[], fleet=len(plan.roles) + len(spares),
                         gap_s=data["gap_s"], checks=data["checks"], end_t=data["end_t"], t0=data["t0"],
                         tried=data.get("tried", []))
    sched.takeoff = {n: float(t) for n, t in (data.get("takeoff") or {}).items()}
    sched.partial = bool(data.get("partial"))
    return sched
