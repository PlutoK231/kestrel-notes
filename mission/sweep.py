"""
sweep.py - the sweep schedule (SPEC section 4.3).

Every move is a "trapezoid": start at rest, speed up at a, cruise at v, slow
down at a, stop. Positions and velocities come from formulas of time, so a
drone (or, later, every drone in the line) can work out where it should be
at any sim time without messages.

  * trapezoid()   one straight move, rest to rest
  * y_ref()       the shared line schedule for later tasks (T6): start at y = 0
                  at rest, run north to +y_turn, then back and forth for ever
  * Route         a list of straight segments flown one after another; used
                  by T4's single drone flying the lanes lawnmower style
  * lawnmower()   lane 0 north, shift east to lane 1, lane 1 south, ... and at
                  the far side back west again (lane order 0,1,..,n-1,n-2,..,0,1,..)
"""

import math
from dataclasses import dataclass

from mission.planner import move_time


def trapezoid(distance_m, speed_mps, accel_mps2, t):
    """Where we are on a straight rest-to-rest move of length distance_m, t seconds in.
    Returns (distance covered, speed), both >= 0. Before 0: at the start; after the
    end: at the end, stopped."""
    d, v, a = abs(distance_m), speed_mps, accel_mps2
    total = move_time(d, v, a)
    if t <= 0:
        return 0.0, 0.0
    if t >= total:
        return d, 0.0
    if d < v * v / a:                     # too short to reach v: a triangle
        v = math.sqrt(d * a)
    t_acc = v / a                         # time to reach top speed
    if t < t_acc:                         # speeding up
        return 0.5 * a * t * t, a * t
    if t < total - t_acc:                 # cruising
        return 0.5 * a * t_acc * t_acc + v * (t - t_acc), v
    left = total - t                      # slowing down
    return d - 0.5 * a * left * left, a * left


def trapezoid_accel(distance_m, speed_mps, accel_mps2, t):
    """Acceleration along the move at time t: +a while speeding up, 0 cruising,
    -a while slowing down (sent to the autopilot as feed-forward, T4)."""
    d, v, a = abs(distance_m), speed_mps, accel_mps2
    total = move_time(d, v, a)
    if t <= 0 or t >= total:
        return 0.0
    if d < v * v / a:
        v = math.sqrt(d * a)
    t_acc = v / a
    if t < t_acc:
        return a
    if t < total - t_acc:
        return 0.0
    return -a


def y_ref(t, y_turn, speed_mps, accel_mps2):
    """Shared line schedule (SPEC 4.3) for later tasks: (y, dy/dt) at t seconds after
    START. At t = 0 the line is at rest on y = 0; it runs north to +y_turn, then
    passes south to -y_turn, north to +y_turn, ... without pausing."""
    first = move_time(y_turn, speed_mps, accel_mps2)
    if t < first:
        s, ds = trapezoid(y_turn, speed_mps, accel_mps2, t)
        return s, ds
    full = move_time(2 * y_turn, speed_mps, accel_mps2)
    k, tau = divmod(t - first, full)
    s, ds = trapezoid(2 * y_turn, speed_mps, accel_mps2, tau)
    if int(k) % 2 == 0:                   # southbound pass
        return y_turn - s, -ds
    return -y_turn + s, ds                # northbound pass


@dataclass(frozen=True)
class Segment:
    start: tuple          # (x, y)
    end: tuple            # (x, y)
    kind: str             # "pass" (along a lane) or "shift" (to the next lane)
    lane: int             # the lane being flown (for a shift: the lane it goes to)


class Route:
    """Segments flown back to back, each as a trapezoid. ref(t) gives the target
    position, velocity and acceleration t seconds after the route started.

    smooth_s > 0 averages each trapezoid over a moving window of smooth_s seconds.
    That keeps the top speed and top acceleration, but the acceleration now ramps
    up and down over smooth_s instead of jumping (jerk = a / smooth_s). The
    autopilot limits its own jerk (ArduCopter PSC_JERK_XY, default 5 m/s^3), and
    without this it overshot the speed by ~1.4 m/s after each speed-up (T4 test).
    Each segment then takes smooth_s longer.
    """

    SAMPLES = 16          # points used to average the position over the window

    def __init__(self, segments, speed_mps, accel_mps2, smooth_s=0.0):
        self.segments = list(segments)
        self.v, self.a, self.tau = speed_mps, accel_mps2, smooth_s
        self.starts = []                  # start time of each segment
        t = 0.0
        for seg in self.segments:
            self.starts.append(t)
            t += move_time(math.dist(seg.start, seg.end), self.v, self.a) + self.tau
        self.duration = t

    def _profile(self, length, t):
        """(distance, speed, acceleration) along one segment, smoothed if tau > 0."""
        v, a, tau = self.v, self.a, self.tau
        if tau <= 0:
            s, ds = trapezoid(length, v, a, t)
            return s, ds, trapezoid_accel(length, v, a, t)
        # Moving average over [t - tau, t]: speed and acceleration are exact differences.
        s1, ds1 = trapezoid(length, v, a, t)
        s0, ds0 = trapezoid(length, v, a, t - tau)
        speed, accel = (s1 - s0) / tau, (ds1 - ds0) / tau
        n = self.SAMPLES                  # position: midpoint-rule average of the window
        pos = sum(trapezoid(length, v, a, t - tau + (k + 0.5) * tau / n)[0] for k in range(n)) / n
        return pos, speed, accel

    def ref(self, t):
        """(x, y, vx, vy, ax, ay, index of the segment, cruising?) at time t (ENU)."""
        i = 0
        while i + 1 < len(self.segments) and t >= self.starts[i + 1]:
            i += 1
        seg = self.segments[i]
        (x0, y0), (x1, y1) = seg.start, seg.end
        length = math.dist(seg.start, seg.end)
        s, ds, dds = self._profile(length, t - self.starts[i])
        ux, uy = ((x1 - x0) / length, (y1 - y0) / length) if length > 0 else (0.0, 0.0)
        cruising = abs(ds - self.v) < 1e-6
        return x0 + ux * s, y0 + uy * s, ux * ds, uy * ds, ux * dds, uy * dds, i, cruising


def lane_order(n_lanes, count):
    """The first `count` lane numbers of the back-and-forth order 0,1,..,n-1,n-2,..,1,0,1,.."""
    if n_lanes == 1:
        return [0] * count
    period = 2 * (n_lanes - 1)
    out = []
    for k in range(count):
        p = k % period
        out.append(p if p < n_lanes else period - p)
    return out


def lawnmower(lane_xs, y_turn, passes):
    """Segments for `passes` lane passes: lane 0 northbound from -y_turn, then each
    pass in the opposite direction, with a shift segment at the turn point between
    two passes on different lanes."""
    segments = []
    lanes = lane_order(len(lane_xs), passes)
    for k, lane in enumerate(lanes):
        north = (k % 2 == 0)
        y0, y1 = (-y_turn, y_turn) if north else (y_turn, -y_turn)
        if k > 0 and lanes[k - 1] != lane:
            segments.append(Segment((lane_xs[lanes[k - 1]], y0), (lane_xs[lane], y0), "shift", lane))
        segments.append(Segment((lane_xs[lane], y0), (lane_xs[lane], y1), "pass", lane))
    return segments


def line_route(x, y_turn, passes, speed_mps, accel_mps2, smooth_s):
    """The shared line schedule as a smoothed Route (SPEC 4.3 + the T4 ramp): the line
    starts at rest on y = 0, runs north to +y_turn, then passes south and north between
    the turn points. Every surveyor flies this same profile at its own x, all with the
    same start time t0, so the line stays straight with no messages. Each segment ends
    at rest at a turn point, which is where a stop (RECALL) happens."""
    segs = [Segment((x, 0.0), (x, y_turn), "pass", 0)]
    north = False
    for _ in range(passes):
        y0, y1 = (-y_turn, y_turn) if north else (y_turn, -y_turn)
        segs.append(Segment((x, y0), (x, y1), "pass", 0))
        north = not north
    return Route(segs, speed_mps, accel_mps2, smooth_s)


class LineSchedule:
    """The shared line schedule with a cruise speed PER PASS (speed loop, D20, task T6a).

    Same segments as line_route(): 0 -> +y_turn, then passes between the turn points. Every
    segment starts and ends at rest at a turn point, so the speed may change there without
    breaking the line. speeds: {segment index: cruise speed}; a segment without an entry
    keeps the previous segment's speed. Every agent applies the same SPEED commands from
    the GCS, which name the segment well before it starts, so every agent computes the same
    schedule. Offers the same ref() / starts / duration as Route."""

    def __init__(self, x, y_turn, passes, speed_mps, accel_mps2, smooth_s):
        self.x, self.y_turn, self.a, self.tau = x, y_turn, accel_mps2, smooth_s
        self.base = speed_mps
        self.segs = line_route(x, y_turn, passes, speed_mps, accel_mps2, smooth_s).segments
        self.speeds = {}
        self._cache = None

    def set_speed(self, seg, v):
        self.speeds[seg] = v
        self._cache = None

    def set_turn_y(self, from_seg, y_new, cut=False):
        """T7r2 (D50, two relays lost): from segment `from_seg` on, the line turns at +-y_new
        instead. Segment from_seg starts where the previous one ended (at rest at the old
        turn row) and runs to the opposite NEW turn row; later passes run between +-y_new.
        Every agent applies the same numbered command, so every schedule stays the same.

        cut=True (decision 100): segment from_seg is the pass IN PROGRESS; it keeps its start
        and its direction but now ends at the new turn row. The line's position does not
        change until that pass starts braking for the nearer end (cut_keeps_ref checks this
        before the GCS chooses it). T7r2 lab round 4, two relays killed: the pull-in applied
        only from the NEXT pass, the pass in progress still ran to the old row 229 m out,
        which two relays cannot reach (hop 125 m), and the recall stopped the line there."""
        if from_seg < 0 or from_seg >= len(self.segs) or (from_seg < 1 and not cut):
            return
        x = self.x
        if cut:
            y0 = self.segs[from_seg].start[1]
            end = self.segs[from_seg].end[1]
            sign = 1.0 if end > y0 else -1.0     # keep this pass's direction
        else:
            y0 = self.segs[from_seg - 1].end[1]
            sign = -1.0 if y0 > 0 else 1.0       # the next pass runs toward the other side
        segs = list(self.segs[:from_seg])
        y_from, y_to = y0, sign * y_new
        for _k in range(from_seg, len(self.segs)):
            segs.append(Segment((x, y_from), (x, y_to), "pass", 0))
            y_from, y_to = y_to, -y_to
        self.segs = segs
        self.y_turn = y_new
        self._cache = None

    def cut_keeps_ref(self, seg, y_new, t_rel, tol_m=0.01):
        """Decision 100: may the pass `seg` (in progress) be cut to end at the turn row
        +-y_new? Only if it is a pass that has not yet reached y_new, and the cut schedule
        still gives the same line position at t_rel (sim s after the sweep start; give it
        a lead so every agent applies the cut while nothing has changed yet)."""
        if seg < 0 or seg >= len(self.segs):
            return False
        s = self.segs[seg]
        if s.kind != "pass" or abs(s.end[1]) <= y_new + 1e-6 or abs(s.start[1] - s.end[1]) < 1e-6:
            return False
        starts = self.starts
        end_t = starts[seg + 1] if seg + 1 < len(starts) else self.duration
        if not starts[seg] <= t_rel < end_t:
            return False
        trial = LineSchedule.__new__(LineSchedule)
        trial.__dict__.update(self.__dict__)
        trial.segs, trial.speeds, trial._cache = list(self.segs), dict(self.speeds), None
        trial.set_turn_y(seg, y_new, cut=True)
        a, b = self.ref(t_rel), trial.ref(t_rel)
        return math.hypot(a[0] - b[0], a[1] - b[1]) <= tol_m and abs(a[3] - b[3]) <= tol_m

    def speed_of(self, k):
        v = self.base
        for i in range(k + 1):
            v = self.speeds.get(i, v)
        return v

    def _routes(self):
        if self._cache is None:
            routes, starts, t = [], [], 0.0
            for k, seg in enumerate(self.segs):
                r = Route([seg], self.speed_of(k), self.a, self.tau)
                routes.append(r)
                starts.append(t)
                t += r.duration
            self._cache = (routes, starts, t)
        return self._cache

    @property
    def starts(self):
        return self._routes()[1]

    @property
    def duration(self):
        return self._routes()[2]

    @property
    def segments(self):
        return self.segs

    def segment_at(self, t):
        routes, starts, _ = self._routes()
        i = 0
        while i + 1 < len(starts) and t >= starts[i + 1]:
            i += 1
        return i

    def ref(self, t):
        routes, starts, _ = self._routes()
        i = self.segment_at(t)
        x, y, vx, vy, ax, ay, _j, cruising = routes[i].ref(t - starts[i])
        return x, y, vx, vy, ax, ay, i, cruising


class PassResync:
    """D29 (b), task T6d: start every sweep pass from where the drone REALLY is, then win
    any lag back slowly.

    The problem (T6c): a drone drifted 0.5 m past a turn point. The next pass's command
    started at the turn point, so the autopilot saw a 0.5 m position error and caught it
    up on its own, faster than we command (9.865 m/s in the kit log, limit 9.9).

    The fix, at every turn point (the start of each schedule segment):
      * anchor(): measure how far the drone is BEHIND the shared schedule along the new
        pass (its "lag", metres; negative = ahead). Our command then starts exactly at the
        drone's own along-track position, so there is no error for the autopilot to chase.
      * target(): during the pass the command is the schedule point moved back by the
        remaining lag. The lag shrinks by at most catchup_mps every second, so the drone
        flies at most catchup_mps faster than the line's cruise (a drone that is ahead
        flies at most catchup_mps slower, never backwards). Once the lag is 0 the drone is
        back on the shared schedule; every turn is a new sync point, so errors never add
        up from one pass to the next.
    Pure arithmetic, no drone access (tested in mission/tests/test_t6d.py)."""

    def __init__(self, catchup_mps):
        self.catchup = float(catchup_mps)
        self.seg = None              # the segment we last anchored on
        self.lag = 0.0               # metres behind the schedule along the pass (now)
        self.dir = (0.0, 0.0)        # unit vector of the pass
        self.anchor_lag = 0.0        # the lag measured at the last turn (for the log)

    def anchor(self, seg, seg_start, seg_end, sched_xy, drone_xy):
        """At the start of segment `seg`: measure and remember the lag. Returns it (m)."""
        dx, dy = seg_end[0] - seg_start[0], seg_end[1] - seg_start[1]
        n = math.hypot(dx, dy)
        self.dir = (dx / n, dy / n) if n > 0 else (0.0, 0.0)
        self.lag = ((sched_xy[0] - drone_xy[0]) * self.dir[0] + (sched_xy[1] - drone_xy[1]) * self.dir[1])
        self.seg, self.anchor_lag = seg, self.lag
        return self.lag

    def target(self, x, y, vx, vy, ax, ay, dt):
        """The schedule's (x, y, vx, vy, ax, ay) at this tick -> the drone's own command,
        dt sim seconds after the previous tick. The along-track speed is changed by at most
        catchup_mps (the acceleration feed-forward is the schedule's own)."""
        ux, uy = self.dir
        v_along = vx * ux + vy * uy                  # the schedule's speed along the pass
        old = self.lag
        if dt > 0 and old != 0.0:
            step = self.catchup * dt
            if old > 0:
                self.lag = max(0.0, old - step)      # behind: speed up a little
            else:
                # ahead: slow down a little, but never so much that we would fly backwards
                self.lag = min(0.0, old + min(step, max(0.0, v_along) * dt))
        rate = (old - self.lag) / dt if dt > 0 else 0.0   # + = faster than the schedule
        return (x - self.lag * ux, y - self.lag * uy, vx + rate * ux, vy + rate * uy, ax, ay)
