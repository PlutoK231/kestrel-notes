"""
fake_autopilot.py - a small model of ArduCopter's position controller for the dry runs
(task T6c, decision D28 d).

T6a's fake drones jumped to every target at once, so they could never brake late or fly
too fast, and the dry runs missed both T6b failures. This model flies the way the real
autopilot does, with limits measured from T6b's kit log (analysis/accel_measure.py):

  1. Position loop: wanted velocity = our velocity feed-forward + a correction toward the
     target (ArduPilot's "square-root controller": proportional when close, and never
     faster than it could still stop when far). Capped at the autopilot's own top speed
     (about 10 m/s: T4b and T6b saw 10.05 when a position-only target ran away from the
     drone). T6e: with a velocity feed-forward the correction comes ON TOP of it, so the
     cap is higher (chase_speed_mps; the T6d night's kit log showed up to 11.6 m/s).
  2. Velocity loop: wanted acceleration = our acceleration feed-forward + a gain x the
     velocity error.
  3. The real acceleration follows the wanted one at a limited rate (jerk), and is capped:
     speeding up at most accel_max, braking at most brake_max. The jerk limit is what makes
     the drone overshoot its speed by a few percent after it accelerates, as the real one
     does (T4: about 4% at 9.0 m/s).

Pure Python, no simulator. Every number comes from the fake_drone block of mission.yaml.
"""

import math


def _clamp_norm(vx, vy, cap):
    n = math.hypot(vx, vy)
    if n > cap > 0:
        return vx * cap / n, vy * cap / n
    return vx, vy


def sqrt_controller(error, p, accel):
    """ArduPilot's correction speed for a position error: p x error near the target, and
    sqrt(2 a (error - a/2p^2)) further out, so the correction never asks for more braking
    than `accel` can give."""
    e = abs(error)
    lin = accel / (p * p)
    if e <= lin:
        c = p * e
    else:
        c = math.sqrt(2.0 * accel * (e - lin / 2.0))
    return math.copysign(c, error)


class FakeAutopilot:
    """State and physics of one fake drone. step(dt) moves it on by dt sim seconds."""

    def __init__(self, xyz, cfg):
        self.c = cfg
        self.p = list(xyz)                  # position (ENU)
        self.v = [0.0, 0.0, 0.0]            # velocity
        self.a = [0.0, 0.0]                 # horizontal acceleration (the jerk-limited state)
        self.target = list(xyz)             # position target
        self.vff = [0.0, 0.0, 0.0]          # velocity feed-forward
        self.aff = [0.0, 0.0]               # acceleration feed-forward (horizontal)
        self.has_vff = False                # the last target carried a velocity feed-forward
        self.land_rate = None               # LAND mode: descend at this rate, hold x, y

    def set_target(self, xyz, velocity=None, acceleration=None):
        self.target = list(xyz)
        self.has_vff = velocity is not None
        self.vff = list(velocity) if velocity else [0.0, 0.0, 0.0]
        self.aff = list(acceleration[:2]) if acceleration else [0.0, 0.0]
        self.land_rate = None

    def land(self, rate):
        """LAND mode: stop over the current point and come straight down at `rate`."""
        self.target = [self.p[0], self.p[1], self.p[2]]
        self.vff, self.aff, self.land_rate = [0.0, 0.0, 0.0], [0.0, 0.0], rate

    def step(self, dt):
        c = self.c
        # ArduCopter's guided mode moves the target on with the velocity and acceleration
        # feed-forward between our messages (5 Hz), so the target does not stand still.
        if self.land_rate is None:
            for i in (0, 1):
                self.target[i] += self.vff[i] * dt + 0.5 * self.aff[i] * dt * dt
                self.vff[i] += self.aff[i] * dt
            self.target[2] += self.vff[2] * dt
        # --- horizontal: position loop -> wanted velocity ---
        ex, ey = self.target[0] - self.p[0], self.target[1] - self.p[1]
        e = math.hypot(ex, ey)
        corr = sqrt_controller(e, c["pos_p"], c["brake_max_mps2"]) if e > 1e-9 else 0.0
        wx = self.vff[0] + (corr * ex / e if e > 1e-9 else 0.0)
        wy = self.vff[1] + (corr * ey / e if e > 1e-9 else 0.0)
        cap = c.get("chase_speed_mps", c["autopilot_speed_mps"]) if self.has_vff else c["autopilot_speed_mps"]
        wx, wy = _clamp_norm(wx, wy, cap)
        # --- velocity loop -> wanted acceleration ---
        # T6g: accel_ff_gain > 1 = the real autopilot speeds up harder than our acceleration
        # feed-forward asks (T6e kit log: 0 -> 6.6 m/s in 1.5 s, about 5 m/s^2, when we asked
        # for 2.5), which is what makes it overshoot after a restart from a stop.
        kff = c.get("accel_ff_gain", 1.0)
        ax = kff * self.aff[0] + c["vel_p"] * (wx - self.v[0])
        ay = kff * self.aff[1] + c["vel_p"] * (wy - self.v[1])
        # Limit: speeding up (along the velocity) at most accel_max; braking and turning
        # at most brake_max in total.
        sp = math.hypot(self.v[0], self.v[1])
        if sp > 1e-6:
            ux, uy = self.v[0] / sp, self.v[1] / sp
            along = ax * ux + ay * uy
            px, py = ax - along * ux, ay - along * uy
            along = min(along, c["accel_max_mps2"])
            ax, ay = along * ux + px, along * uy + py
        ax, ay = _clamp_norm(ax, ay, c["brake_max_mps2"])
        # --- jerk limit: the real acceleration moves toward the wanted one ---
        jx, jy = _clamp_norm(ax - self.a[0], ay - self.a[1], c["jerk_max_mps3"] * dt)
        self.a[0] += jx
        self.a[1] += jy
        vx0, vy0 = self.v[0], self.v[1]
        self.v[0] += self.a[0] * dt
        self.v[1] += self.a[1] * dt
        self.p[0] += 0.5 * (vx0 + self.v[0]) * dt
        self.p[1] += 0.5 * (vy0 + self.v[1]) * dt
        # --- vertical: simple first-order follow with rate caps ---
        if self.land_rate is not None:
            wz = -self.land_rate
        else:
            wz = self.vff[2] + c["pos_p_z"] * (self.target[2] - self.p[2])
            wz = max(-c["descent_max_mps"], min(c["climb_max_mps"], wz))
        dvz = max(-c["accel_z_mps2"] * dt, min(c["accel_z_mps2"] * dt, wz - self.v[2]))
        vz0 = self.v[2]
        self.v[2] += dvz
        self.p[2] += 0.5 * (vz0 + self.v[2]) * dt
        if self.p[2] < 0.19:                # the ground
            self.p[2], self.v[2] = 0.19, max(0.0, self.v[2])
