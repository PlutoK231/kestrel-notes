"""
path.py - one continuous smoothed route along a polyline (task T6c, decision D28 a).

T6b: the return path was flown as separate legs, each ending at rest, so the drone in
front stopped at a corner while the one behind was still at cruise speed. Here a whole
route (for example "from where I am, along the spine, to my queue point") is ONE path:

  * Path         the polyline with every corner replaced by a circular arc. The arc's
                 radius is v^2 / lateral_accel, so a corner can be flown at cruise speed
                 (if the legs are too short for that radius, a smaller one is used and the
                 speed on that arc is lowered to sqrt(lateral_accel x radius)).
  * PathFlight   where we are along the path (s) and how fast we move along it (w). Each
                 tick the caller gives the extra speed limits (following the drone ahead,
                 a safety hold) and gets back the target point, velocity and acceleration.
                 The speed never exceeds the cruise speed, changes at most at accel_mps2,
                 eases into a new speed over smooth_s (no sudden end of an acceleration, so
                 the autopilot does not overshoot, T4), and slows in time for the end of
                 the path and for any slower arc. A hold brakes at accel_mps2.

Pure functions and classes (no simulator), unit-tested in mission/tests/test_t6c.py.
"""

import math


class Path:
    """A polyline with rounded corners. Pieces are ("line", start, unit, length) or
    ("arc", centre, radius, start angle, signed sweep, length)."""

    def __init__(self, points, cruise_mps, lateral_accel_mps2, min_leg_m=0.5):
        pts = [tuple(points[0])]
        for p in points[1:]:
            if math.dist(p, pts[-1]) >= min_leg_m:
                pts.append(tuple(p))
        if len(pts) == 1:
            pts.append(pts[0])
        self.points = pts
        self.cruise, self.lat = cruise_mps, lateral_accel_mps2
        want_r = cruise_mps * cruise_mps / lateral_accel_mps2
        n = len(pts)
        legs = [math.dist(pts[i], pts[i + 1]) for i in range(n - 1)]
        # Corner i (at pts[i], 0 < i < n-1): turn angle and the tangent length it may use.
        tangent = [0.0] * n
        radius = [0.0] * n
        for i in range(1, n - 1):
            a, b, c = pts[i - 1], pts[i], pts[i + 1]
            d1 = ((b[0] - a[0]) / legs[i - 1], (b[1] - a[1]) / legs[i - 1])
            d2 = ((c[0] - b[0]) / legs[i], (c[1] - b[1]) / legs[i])
            turn = math.acos(max(-1.0, min(1.0, d1[0] * d2[0] + d1[1] * d2[1])))
            if turn < math.radians(1.0):
                continue
            k = math.tan(turn / 2.0)
            avail_in = legs[i - 1] if i == 1 else legs[i - 1] / 2.0
            avail_out = legs[i] if i == n - 2 else legs[i] / 2.0
            r = min(want_r, min(avail_in, avail_out) / k)
            radius[i], tangent[i] = r, r * k
        self.pieces, self.limits = [], []          # limits: (s at arc start, s at arc end, speed)
        s = 0.0
        cur = pts[0]
        for i in range(n - 1):
            a, b = pts[i], pts[i + 1]
            L = legs[i]
            u = ((b[0] - a[0]) / L, (b[1] - a[1]) / L) if L > 0 else (1.0, 0.0)
            end_trim = tangent[i + 1] if i + 1 < n - 1 else 0.0
            line_end = (b[0] - u[0] * end_trim, b[1] - u[1] * end_trim)
            ll = math.dist(cur, line_end)
            if ll > 1e-9:
                self.pieces.append(("line", cur, u, ll))
                s += ll
            cur = line_end
            if i + 1 < n - 1 and radius[i + 1] > 0:
                c2 = pts[i + 2]
                L2 = legs[i + 1]
                u2 = ((c2[0] - b[0]) / L2, (c2[1] - b[1]) / L2)
                cross = u[0] * u2[1] - u[1] * u2[0]
                side = 1.0 if cross > 0 else -1.0          # +1: turning left
                r = radius[i + 1]
                centre = (cur[0] - side * u[1] * r, cur[1] + side * u[0] * r)
                ang0 = math.atan2(cur[1] - centre[1], cur[0] - centre[0])
                turn = math.acos(max(-1.0, min(1.0, u[0] * u2[0] + u[1] * u2[1])))
                sweep = side * turn
                length = r * turn
                self.pieces.append(("arc", centre, r, ang0, sweep, length))
                self.limits.append((s, s + length, math.sqrt(lateral_accel_mps2 * r)))
                s += length
                cur = (b[0] + u2[0] * tangent[i + 1], b[1] + u2[1] * tangent[i + 1])
        if not self.pieces:
            self.pieces.append(("line", pts[0], (1.0, 0.0), 0.0))
        self.length = s

    def at(self, s):
        """(x, y, tangent x, tangent y, curvature with sign: + left) at arc length s."""
        s = max(0.0, min(self.length, s))
        for p in self.pieces:
            L = p[3] if p[0] == "line" else p[5]
            if s <= L or p is self.pieces[-1]:
                if p[0] == "line":
                    _, a, u, _L = p
                    return a[0] + u[0] * s, a[1] + u[1] * s, u[0], u[1], 0.0
                _, c, r, ang0, sweep, _L = p
                side = 1.0 if sweep > 0 else -1.0
                ang = ang0 + side * s / r
                x, y = c[0] + r * math.cos(ang), c[1] + r * math.sin(ang)
                tx, ty = -side * math.sin(ang), side * math.cos(ang)
                return x, y, tx, ty, side / r
            s -= L
        raise AssertionError("unreachable")

    def project(self, xy):
        """(arc length of the path point nearest xy, distance to it)."""
        best = (math.inf, 0.0)
        s0 = 0.0
        for p in self.pieces:
            if p[0] == "line":
                _, a, u, L = p
                f = max(0.0, min(L, (xy[0] - a[0]) * u[0] + (xy[1] - a[1]) * u[1]))
                d = math.dist(xy, (a[0] + u[0] * f, a[1] + u[1] * f))
                if d < best[0]:
                    best = (d, s0 + f)
            else:
                L = p[5]
                n = max(2, int(L))                     # an arc: check points about 1 m apart
                for k in range(n + 1):
                    x, y, *_ = self.at(s0 + L * k / n)
                    d = math.dist(xy, (x, y))
                    if d < best[0]:
                        best = (d, s0 + L * k / n)
            s0 += L
        return best[1], best[0]

    def speed_cap(self, s, accel, lag_s):
        """Highest speed at arc length s from which we can still slow down (at accel, after
        a delay of lag_s while the speed eases in) for every slower arc ahead and stop at the
        end of the path."""
        cap = self.cruise
        for a0, a1, v in self.limits:
            if a0 <= s <= a1:
                cap = min(cap, v)
            elif s < a0 and v < self.cruise - 1e-6:
                cap = min(cap, stop_speed(a0 - s, accel, lag_s, v))
        return min(cap, stop_speed(self.length - s, accel, lag_s))


def stop_speed(d, accel, lag_s, v_end=0.0):
    """Largest w with w * lag_s + (w^2 - v_end^2) / (2 accel) <= d."""
    if d <= 0:
        return v_end
    b = accel * lag_s
    return max(v_end, -b + math.sqrt(b * b + v_end * v_end + 2.0 * accel * d))


class PathFlight:
    """Flying one Path: the progress s and speed w, advanced by step(dt, cap, hold)."""

    def __init__(self, path, accel_mps2, smooth_s, w0=0.0, start_accel_mps2=None):
        """start_accel_mps2 (T6h, D32 gentle starts): speed up at most this hard; braking (a
        hold, the end of the path) still uses accel_mps2. None: accel_mps2 both ways."""
        self.path, self.a, self.tau = path, accel_mps2, max(1e-3, smooth_s)
        self.a_up = min(accel_mps2, start_accel_mps2) if start_accel_mps2 else accel_mps2
        self.s, self.w, self.acc = 0.0, min(w0, path.cruise), 0.0

    @property
    def done(self):
        return self.s >= self.path.length - 1e-6 and self.w <= 1e-6

    def step(self, dt, cap=math.inf, hold=False):
        """Advance by dt. cap: an extra speed limit (following the drone ahead); hold: brake
        to a stop. Returns (x, y, vx, vy, ax, ay) of the target now."""
        p = self.path
        limit = min(cap, p.speed_cap(self.s, 0.8 * self.a, self.tau))
        if hold:
            acc = -self.a if self.w > 0 else 0.0
        else:
            # Ease toward the limit over tau; never more than accel either way.
            acc = max(-self.a, min(self.a_up, (limit - self.w) / self.tau))
            if self.w > limit + 0.5:                  # well over (a sudden new cap): brake hard
                acc = -self.a
        w_new = max(0.0, self.w + acc * dt)
        if not hold:
            w_new = min(w_new, max(limit, self.w - self.a * dt))
        self.acc = (w_new - self.w) / dt if dt > 0 else 0.0
        self.s = min(p.length, self.s + 0.5 * (self.w + w_new) * dt)
        self.w = w_new
        if self.s >= p.length - 1e-6:
            self.s, self.w, self.acc = p.length, 0.0, 0.0
        x, y, tx, ty, k = p.at(self.s)
        nx, ny = -ty, tx                               # left normal
        lat = self.w * self.w * k
        return (x, y, tx * self.w, ty * self.w, tx * self.acc + nx * lat, ty * self.acc + ny * lat)

    def tangent(self):
        _x, _y, tx, ty, _k = self.path.at(self.s)
        return tx, ty


def follow_speed_cap(path, s_me, me_xyz, others, r_safe, accel, margin_m, reaction_s, lateral_m, vertical_m,
                     airborne_above_m):
    """Owner's addition to D28 b: the highest speed at which we could still stop behind the
    nearest drone AHEAD of us on our path if it braked, from its heartbeat position and
    velocity. For each drone within lateral_m of the path ahead of us (s > s_me) and within
    vertical_m of our height:
        gap - (own braking distance - its braking distance) - own speed x reaction_s
            >= r_safe + margin_m
    with braking distances v^2 / (2 accel) and "its speed" = its velocity along our path.
    others: {name: (x, y, z, vx, vy, vz)} (our neighbour table). Returns the lowest such
    speed (infinity if nobody is ahead)."""
    cap = math.inf
    for _n, (x, y, z, vx, vy, _vz) in others.items():
        if z <= airborne_above_m or abs(z - me_xyz[2]) > vertical_m:
            continue
        s_o, lat = path.project((x, y))
        if lat > lateral_m or s_o <= s_me + 0.5:
            continue                                   # not on our path ahead of us
        gap = math.dist(me_xyz, (x, y, z))
        _x, _y, tx, ty, _k = path.at(s_o)
        v_lead = max(0.0, vx * tx + vy * ty)
        room = gap - r_safe - margin_m + v_lead * v_lead / (2.0 * accel)
        w = stop_speed(room, accel, reaction_s) if room > 0 else 0.0
        cap = min(cap, w)
    return cap
