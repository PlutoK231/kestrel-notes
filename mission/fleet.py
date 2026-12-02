"""
fleet.py - the flight library (SPEC section 5, task T3).

One mission program controls every drone (decision D1). This file gives it:

  * Fleet          reads the manifest that 'uavsim up' writes, opens one MAVLink
                   connection per drone and keeps them all in one process.
  * fleet.drone()  a per-drone handle. Agents (later tasks) use ONLY their own
                   drone's handle: its own telemetry and its own commands.
  * telemetry      each drone has a background reader thread that keeps a cache
                   of the drone's latest position, velocity, heading, armed state,
                   flight mode and clocks.
  * sim clock      all waiting and timeouts use SIMULATED time read from the
                   drone's own telemetry, never the wall clock (SPEC section 2).
                   The wall clock is used only to pause between polls and as a
                   last-resort "link lost" guard.
  * commands       GUIDED mode, arm, take off, camera down, land on the drone's own
                   pad. Each returns a Result: ok or not, plus why.
  * moving         HORIZONTAL legs are always flown on our own smoothed route
                   (fly_to / follow_route: path points with velocity and acceleration
                   feed-forward at 5 Hz, speed from mission.yaml), never as a plain
                   "go to this point": the autopilot flies those at its own default
                   speed, which broke the 9.9 m/s limit (T4b, decisions D18/D19).
                   Height changes (change_altitude) are vertical only and slow by
                   design (autopilot climb 2.5 m/s, descent 1.5 m/s). goto() refuses
                   any move of more than goto_max_horizontal_m sideways.

Frames (kit manual section 1): we work in ENU, metres from the forest centre
(x east, y north, z up). MAVLink LOCAL_POSITION_NED uses the same origin with
north = y, east = x, down = -z. Headings are compass headings in degrees:
0 = facing north, 90 = facing east (SPEC section 4.1 "yaw 0, facing north").

The drones' autopilot "home" is the forest centre, so the autopilot's own
return-to-launch mode would fly into the forest. This library never uses it:
to come home it flies to the drone's spawn pad from the manifest and lands.

Honest autonomy (SPEC section 5): only radio.py may call
Fleet.positions_for_radio(). Nothing here reads Gazebo topics.
"""

import json
import math
import threading
import time
from collections import deque
from dataclasses import dataclass, field

from pymavlink import mavutil

from mission.safety import Geofence, fence_from_config
from mission.sweep import Route, Segment

MAV = mavutil.mavlink

# ArduCopter flight-mode numbers (ArduCopter's custom_mode values).
MODE_NUMBER = {"GUIDED": 4, "LAND": 9}
MODE_NAME = mavutil.mode_mapping_bynumber(MAV.MAV_TYPE_QUADROTOR)

# SET_POSITION_TARGET_LOCAL_NED "ignore" bits (MAVLink POSITION_TARGET_TYPEMASK).
_IGNORE_VEL = 8 | 16 | 32
_IGNORE_ACC = 64 | 128 | 256
_IGNORE_YAW_RATE = 2048
MASK_POS_YAW = _IGNORE_VEL | _IGNORE_ACC | _IGNORE_YAW_RATE   # position + heading
MASK_POS_VEL_YAW = _IGNORE_ACC | _IGNORE_YAW_RATE             # ... plus velocity feed-forward
MASK_POS_VEL_ACC_YAW = _IGNORE_YAW_RATE                       # ... plus acceleration feed-forward


# ---------------------------------------------------------------------------
# Small helpers (pure functions, unit-tested in mission/tests/).
# ---------------------------------------------------------------------------
def ned_to_enu(north, east, down):
    """MAVLink local NED -> our ENU (x east, y north, z up)."""
    return east, north, -down


def enu_to_ned(x, y, z):
    """Our ENU -> MAVLink local NED (north, east, down)."""
    return y, x, -z


def heading_from_yaw_rad(yaw_rad):
    """MAVLink yaw (radians, clockwise from north) -> heading in degrees 0..360."""
    return math.degrees(yaw_rad) % 360.0


def yaw_rad_from_heading(heading_deg):
    """Heading in degrees (0 = north, 90 = east) -> MAVLink yaw in radians (-pi..pi)."""
    h = heading_deg % 360.0
    if h > 180.0:
        h -= 360.0
    return math.radians(h)


@dataclass(frozen=True)
class VehicleInfo:
    """What the manifest says about one drone. Nothing here is typed in by us."""
    name: str
    sysid: int
    endpoint: str                 # MAVLink address, e.g. "tcp:127.0.0.1:5760"
    spawn_enu: tuple              # (x, y, z) of its own landing pad
    spawn_heading_deg: float      # which way it faces on the pad
    camera_topic: str             # its own ROS 2 camera image topic (None if no camera)


def parse_manifest(manifest):
    """Turn the manifest dictionary into a list of VehicleInfo, in fleet order."""
    vehicles = []
    for v in manifest["vehicles"]:
        x, y, z, _roll, _pitch, yaw_enu = v["spawn"]["enu"]
        # The spawn yaw is an ENU angle (from east, anticlockwise); turn it into a heading.
        heading = (90.0 - math.degrees(yaw_enu)) % 360.0
        camera = None
        for s in v.get("capabilities", {}).get("sensors", []):
            if s.get("kind", "").startswith("camera") and s.get("ros"):
                camera = s["ros"]["topic"]
                break
        vehicles.append(VehicleInfo(
            name=v["name"], sysid=int(v["sysid"]), endpoint=v["endpoints"]["mavlink"],
            spawn_enu=(float(x), float(y), float(z)), spawn_heading_deg=heading,
            camera_topic=camera))
    if not vehicles:
        raise ValueError("manifest lists no vehicles")
    return vehicles


def load_manifest(path):
    with open(path) as f:
        return json.load(f)


@dataclass(frozen=True)
class Motion:
    """How horizontal legs are flown (from mission.yaml): cruise speed, acceleration,
    acceleration ramp and control rate. The same for every drone and every leg."""
    speed_mps: float
    accel_mps2: float
    smoothing_s: float
    rate_hz: float

    @classmethod
    def from_config(cls, cfg):
        return cls(float(cfg["speed_mps"]), float(cfg["accel_mps2"]),
                   float(cfg["fleet"]["route_smoothing_s"]), float(cfg["fleet"]["route_rate_hz"]))


def leg_route(start_xy, end_xy, motion):
    """The planned route for ONE straight horizontal leg (pure function, unit-tested):
    rest to rest, never faster than motion.speed_mps."""
    return Route([Segment(tuple(start_xy), tuple(end_xy), "leg", -1)],
                 motion.speed_mps, motion.accel_mps2, motion.smoothing_s)


def _clamp_norm(vec, cap):
    """vec scaled down (if needed) so its length is at most cap."""
    n = math.sqrt(sum(c * c for c in vec))
    if n > cap and n > 0:
        return [c * cap / n for c in vec]
    return list(vec)


def sqrt_controller(error, gain, accel):
    """Correction speed toward a point `error` metres away: gain x error close in, and
    sqrt(2 accel (error - accel / 2 gain^2)) further out, so stopping at the point never
    needs more than `accel` (the same shape as ArduPilot's position controller)."""
    lin = accel / (gain * gain)
    if error <= lin:
        return gain * error
    return math.sqrt(2.0 * accel * (error - lin / 2.0))


def _crossed_side_inward(fence, a, b):
    """Unit inward normal of the first fence side the segment a-b crosses (None if none)."""
    from mission.safety import _segments_cross
    best = None
    for p, q in getattr(fence, "edges", []):
        if not _segments_cross(a, b, p, q):
            continue
        ex, ey = q[0] - p[0], q[1] - p[1]
        L = math.hypot(ex, ey)
        if L < 1e-9:
            continue
        nx, ny = -ey / L, ex / L
        mx, my = (p[0] + q[0]) / 2, (p[1] + q[1]) / 2
        if not fence.inside_xy(mx + 0.01 * nx, my + 0.01 * ny):
            nx, ny = -nx, -ny
        # distance from a to the crossing (the first side crossed wins)
        den = (b[0] - a[0]) * ey - (b[1] - a[1]) * ex
        tpar = ((p[0] - a[0]) * ey - (p[1] - a[1]) * ex) / den if abs(den) > 1e-12 else 0.0
        if best is None or tpar < best[0]:
            best = (tpar, (nx, ny))
    return best[1] if best else None


class SpeedGovernor:
    """D28 (c): the ONE place every position / velocity target of a mission agent passes
    through before it goes to the autopilot (task T6c).

    It keeps its own "commanded point" g and "commanded velocity" u and moves them toward
    what the agent asked for, never faster than the cruise ceiling (horizontal) or
    vertical_max (vertical), and never changing the velocity faster than accel_mps2.
    The autopilot then follows g, so a target that jumps (T6b: the relay's station-keeping
    point) can no longer make the autopilot chase it at its own top speed (10.05 m/s).

    A request that already respects the limits (our smoothed routes) passes through almost
    unchanged; a small position correction (gain) keeps g on the requested point.
      send(x, y, z, velocity, acceleration)   one request (velocity None = stop there)
      brake()                                 slow down at accel_mps2 to a stop (a "hold")
    After a pause of more than reset_after_s (take-off, waiting on station, LAND) g and u
    start again from the drone's own telemetry.

    T6e LEASH: g and u must stay close to what the drone really does. Every send() and
    brake() first compares them with our own telemetry; if the commanded point is more than
    leash_m from where the drone is (allowing for the autopilot's normal lag_s behind it at
    speed), or the commanded velocity differs from the real one by more than leash_mps,
    the governor starts again from the drone's real position and velocity (reanchor()).
    Why: in the T6d night's queue moves (stop-and-go behind the drone ahead) the real drone
    braked harder than we asked, g ran on 5-10 m ahead of it, and the autopilot then
    chased g at up to 11.6 m/s (kit log) although we never commanded more than 8.3.
    T6g (D31 d) NO RATCHET: a re-anchor takes the drone's real position, but never a velocity
    faster than the governor's own. If the drone is faster than we commanded (the real
    autopilot overshoots by up to 2.4 m/s when it speeds up again after a stop, T6e), we keep
    commanding our slower speed in the drone's direction, so the autopilot brakes instead of
    our command copying its overshoot.

    T6g (D31 a) LIMITS: set_limits(speed, accel) lowers the ceiling and the acceleration for
    one move (the calm landing queue: 5 m/s, 1.5 m/s^2); reset_limits() goes back.

    T6g HARNESS TAKE-OVER: take_over() (the harness's breach stop) re-anchors on the real
    drone and from then on ignores every call from the agent; only the harness's
    harness_brake() / harness_finish() send targets. A lock makes this safe while the
    agent's thread is still running, so the brake can start at once.
    stats: the largest commanded speed and acceleration so far, and how often a request
    had to be limited (for the run summary and the T6c acceptance check)."""

    def __init__(self, drone, clock, h_max_mps, accel_mps2, v_max_mps, v_accel_mps2, gain, reset_after_s,
                 smooth_s=1.0, heading_deg=0.0, leash_m=None, leash_mps=None, lag_s=0.0, log=None,
                 no_ratchet=True, limit_3d_mps=None, fence=None):
        self.drone, self.clock = drone, clock
        self.smooth = max(1e-3, smooth_s)
        self.h_max, self.accel, self.v_max, self.v_accel = h_max_mps, accel_mps2, v_max_mps, v_accel_mps2
        self.h_max0, self.accel0 = h_max_mps, accel_mps2       # the normal limits (reset_limits)
        self.v_max0, self.v_accel0 = v_max_mps, v_accel_mps2
        self.accel_up = None              # T6h (D32): speeding-up limit for one move (None: off)
        self.gain, self.reset_after_s, self.heading = gain, reset_after_s, heading_deg
        self.leash_m, self.leash_mps, self.lag_s = leash_m, leash_mps, lag_s     # T6e (None: off)
        self.no_ratchet = no_ratchet      # T6g (D31 d); False = the T6e re-anchor (for comparison)
        # T7r2 (D48 g): the commanded velocity's 3D size never exceeds this (None: off).
        self.limit_3d = limit_3d_mps
        # T7r2 (task 1.2): every target is checked against the geofence before it is sent
        # (the real Drone does it too; the fake drones of the dry runs did not).
        self.fence = fence
        self.fence_guard_m = 2.0          # (from config: geofence.guard_m)
        # T7r2 decision 92: every COMMANDED point is kept at least this far inside the fence
        # (from config: geofence.clamp_m). Lab run (real simulator, relay killed mid-line):
        # after the corridor-exit corner the autopilot lagged 1.2 m outward, the governor's
        # correction swung the command 4-5 m the other way, and a surveyor touched the
        # corridor's south side (y = -21.0). Before, only points already OUTSIDE were pulled
        # back (to 0.5 m). Plans keep 5 m, so this acts only on such swings.
        self.fence_clamp_m = 0.5
        # T7r2 decision 73: the REAL drone needs about this long to turn its acceleration round
        # (the autopilot's jerk limit, 4.5 m/s^3: from accelerating at ~4 m/s^2 to braking takes
        # about 2 s); the guard judges the real drone's stop point with it.
        self.fence_react_s = 1.0
        # T7r2 decision 93: how hard the REAL drone is assumed to brake when the guard judges its
        # own stop point (None: accel_mps2, as before). Relays set a lower value (config
        # geofence.relay_real_decel_mps2 / relay_react_s): lab run (real simulator, relay killed
        # mid-line), a re-spacing relay crossed the corridor toward its north side at 8.6 m/s
        # although we commanded 6.5 (autopilot overshoot), braked at only ~2.3 m/s^2, and touched
        # the side 0.1 m out. Surveyors keep the old values: their straight sweep runs toward the
        # line ends are planned stops, and a stricter guard would cut their speed there.
        self.fence_real_decel_mps2 = None
        self.no_leash_while_braking = fence is not None     # T7r2 behaviour (T6 tests: unchanged)
        self.log = log                    # optional callable(event dict) for leash events
        self.g = None                     # commanded point (x, y, z)
        self.u = None                     # commanded velocity (vx, vy, vz)
        self.last_t = None
        self._zero_dt = False             # T6g: the next send starts exactly where reanchor() put us
        self._lock = threading.RLock()    # T6g: the harness may brake while the agent still runs
        self.taken_over = False           # T6g: True once the harness's breach stop has the drone
        self.stats = {"sends": 0, "limited": 0, "brakes": 0, "max_cmd_h_mps": 0.0, "max_cmd_v_mps": 0.0,
                      "max_cmd_accel_mps2": 0.0, "leash": 0, "max_gap_m": 0.0, "max_dv_mps": 0.0}

    @classmethod
    def from_config(cls, drone, clock, cfg):
        g = cfg["governor"]
        gov = cls(drone, clock, float(cfg["mission"]["speed_ceiling_mps"]), float(cfg["accel_mps2"]),
                   float(g["vertical_max_mps"]), float(g["vertical_accel_mps2"]), float(g["gain"]),
                   float(g["reset_after_s"]), float(cfg["fleet"]["route_smoothing_s"]),
                   leash_m=g.get("leash_m"), leash_mps=g.get("leash_mps"), lag_s=float(g.get("lag_s", 0.0)),
                   no_ratchet=bool(g.get("no_ratchet", True)),
                   limit_3d_mps=float(cfg["speed_limit_mps"]) if cfg.get("speed_limit_mps") else None,
                   fence=fence_from_config(cfg) if "polygon" in cfg.get("geofence", {}) else None)
        gf = cfg.get("geofence", {})
        gov.fence_guard_m = float(gf.get("guard_m", gov.fence_guard_m))
        gov.fence_clamp_m = float(gf.get("clamp_m", gov.fence_clamp_m))
        return gov

    # ----- limits for one move (T6g, D31 a) -----------------------------------------------
    def set_limits(self, speed_mps=None, accel_mps2=None):
        """Lower ceiling / acceleration for the moves that follow (never above the normal
        ones). None keeps the normal value."""
        with self._lock:
            self.h_max = min(self.h_max0, speed_mps) if speed_mps is not None else self.h_max0
            self.accel = min(self.accel0, accel_mps2) if accel_mps2 is not None else self.accel0

    def set_vertical_limits(self, speed_mps=None, accel_mps2=None):
        """T6h (D32): vertical speed / acceleration for one move (the descent over the pad at
        5 m/s, 1.5 m/s^2). This one may be faster than the normal vertical_max: the owner's
        decision for the final descent. None keeps the normal value."""
        with self._lock:
            self.v_max = speed_mps if speed_mps is not None else self.v_max0
            self.v_accel = accel_mps2 if accel_mps2 is not None else self.v_accel0

    def set_start_accel(self, accel_mps2=None):
        """T6h (D32 gentle starts): while the commanded horizontal speed is RISING, change it
        at most this fast; slowing down and braking keep accel_mps2. None: off."""
        with self._lock:
            self.accel_up = min(self.accel0, accel_mps2) if accel_mps2 is not None else None

    def reset_limits(self):
        self.set_limits(None, None)
        self.set_vertical_limits(None, None)
        self.set_start_accel(None)

    def _leash(self, now, dt):
        """T6e: if our commanded point / velocity have drifted away from what the drone
        really does, start again from the drone (reanchor). Called before every send and
        brake, after _start. Returns True if it re-anchored."""
        if self.leash_m is None or self.g is None:
            return False
        t = self.drone.telemetry()
        # Our point NOW (the autopilot moves it on with u between our targets), against where
        # the drone is plus the autopilot's normal lag_s behind it at speed (T6d: about 0.8 m
        # at 8.5 m/s).
        gx, gy = self.g[0] + self.u[0] * dt, self.g[1] + self.u[1] * dt
        gap = math.hypot(gx - (t.x + t.vx * self.lag_s), gy - (t.y + t.vy * self.lag_s))
        dv = math.hypot(self.u[0] - t.vx, self.u[1] - t.vy)
        st = self.stats
        st["max_gap_m"] = max(st["max_gap_m"], gap)
        st["max_dv_mps"] = max(st["max_dv_mps"], dv)
        if gap <= self.leash_m and dv <= self.leash_mps:
            return False
        if self.no_leash_while_braking and math.hypot(self.u[0], self.u[1]) < math.hypot(t.vx, t.vy) - 0.5:
            # T7r2: we are commanding SLOWER than the drone flies (braking: a turn, a hold, the
            # fence guard). Re-anchoring would copy its higher speed back into our command and
            # undo the braking (dry run, 20 % loss: a surveyor decelerated at only 1.2 m/s^2 and
            # reached the fence). The leash is for the opposite case (T6e: our point running
            # ahead of a drone that braked harder than asked).
            st["leash_skipped_braking"] = st.get("leash_skipped_braking", 0) + 1
            return False
        st["leash"] += 1
        self.reanchor()
        self._zero_dt = False             # the caller already sends this tick with dt = 0
        if self.log:
            self.log({"t": now, "gap_m": round(gap, 2), "dv_mps": round(dv, 2), "speed_mps": round(t.speed, 2)})
        return True

    def _start(self, now):
        """(dt, fresh): the time since the last command, starting again from our own
        telemetry after a pause."""
        if self.last_t is None or now - self.last_t > self.reset_after_s or self.g is None:
            t = self.drone.telemetry()
            self.g = [t.x, t.y, t.z]
            self.u = _clamp_norm([t.vx, t.vy], self.h_max) + [max(-self.v_max, min(self.v_max, t.vz))]
            self._cap_3d()                # (T9-132)
            self.last_t = now
            return 0.0
        if self._zero_dt:
            # T6g (T6e note on D29): just re-anchored on the drone. Moving the point on by the
            # time since the last target would put it u x dt (up to ~1.7 m) ahead of the drone.
            self._zero_dt = False
            return 0.0
        return max(0.0, now - self.last_t)

    def _move(self, want, dt, acc_ff=(0.0, 0.0), brake=False):
        """Change u toward the wanted velocity, move g on, send. Horizontally the change eases
        in over smooth_s (acceleration = feed-forward + (wanted - u) / smooth_s, capped at
        accel_mps2), so the acceleration fades out smoothly as u reaches the wanted speed:
        an acceleration that stops suddenly makes the autopilot overshoot (T4). A brake
        uses the full accel_mps2 at once. Returns the drone's Result."""
        want_h = _clamp_norm(want[:2], self.h_max)
        want_v = max(-self.v_max, min(self.v_max, want[2]))
        if dt > 0:
            if brake:
                ah = _clamp_norm([-self.u[0] / dt, -self.u[1] / dt], self.accel)
            else:
                ah = _clamp_norm([acc_ff[0] + (want_h[0] - self.u[0]) / self.smooth,
                                  acc_ff[1] + (want_h[1] - self.u[1]) / self.smooth], self.accel)
                if self.accel_up is not None:
                    # T6h gentle start: if this step would make us faster, at most accel_up.
                    trial = [self.u[0] + ah[0] * dt, self.u[1] + ah[1] * dt]
                    if math.hypot(*trial) > math.hypot(self.u[0], self.u[1]):
                        ah = _clamp_norm(ah, self.accel_up)
            new_h = _clamp_norm([self.u[0] + ah[0] * dt, self.u[1] + ah[1] * dt], self.h_max)
            dv = max(-self.v_accel * dt, min(self.v_accel * dt, want_v - self.u[2]))
            new = [new_h[0], new_h[1], self.u[2] + dv]
            new = self._fence_velocity(new)          # T7r2: never toward the fence near it
            if self.limit_3d is not None:            # T7r2 (D48 g): never command > 10 m/s in 3D
                n3 = math.sqrt(sum(c * c for c in new))
                if n3 > self.limit_3d:
                    new = [c * self.limit_3d / n3 for c in new]
            acc = [(new[0] - self.u[0]) / dt, (new[1] - self.u[1]) / dt, dv / dt]
            for i in range(3):
                self.g[i] += 0.5 * (self.u[i] + new[i]) * dt
            self.u = new
        else:
            acc = [0.0, 0.0, 0.0]
        st = self.stats
        st["sends"] += 1
        st["max_cmd_h_mps"] = max(st["max_cmd_h_mps"], math.hypot(self.u[0], self.u[1]))
        st["max_cmd_v_mps"] = max(st["max_cmd_v_mps"], abs(self.u[2]))
        st["max_cmd_accel_mps2"] = max(st["max_cmd_accel_mps2"], math.hypot(acc[0], acc[1]))
        st["max_cmd_3d_mps"] = max(st.get("max_cmd_3d_mps", 0.0), math.sqrt(sum(c * c for c in self.u)))
        if self.fence is not None and (self.fence.violation(*self.g) or (
                hasattr(self.fence, "depth") and self.fence.depth(self.g[0], self.g[1]) < self.fence_clamp_m - 1e-6)):
            # T7r2: a commanded point outside the fence is pulled back inside (0.5 m) instead of
            # being refused (a refusal stops the agent: in a real run the drone would then be
            # left with its last target). Counted in the stats and logged by the agent.
            st["fence_clamped"] = st.get("fence_clamped", 0) + 1
            if hasattr(self.fence, "push_inside"):
                self.g[0], self.g[1] = self.fence.push_inside(self.g[0], self.g[1], self.fence_clamp_m)
            self.g[2] = min(self.g[2], self.fence.z_max - 0.5)
            if self.log:
                self.log({"t": self.clock(), "fence_clamp": True, "x": round(self.g[0], 2), "y": round(self.g[1], 2)})
        return self.drone.send_target(self.g[0], self.g[1], self.g[2], self.heading,
                                      velocity=tuple(self.u), acceleration=(acc[0], acc[1], 0.0))

    def _fence_velocity(self, u):
        """T7r2 fence guard: where the drone would stop (commanded point + braking distance at
        the current speed) must stay fence_guard_m inside the geofence; otherwise the velocity
        component toward the nearest fence side is removed (the component along it is kept).
        One safety layer for every agent and manoeuvre: in the T7r2 dry runs drones touched the
        fence at the narrow corridor exit through several different manoeuvres."""
        f = self.fence
        if f is None or not hasattr(f, "push_inside") or self.g is None:
            return u
        sp = math.hypot(u[0], u[1])
        if sp < 1e-6:
            return u
        a = max(self.accel, 0.5)
        m = self.fence_guard_m
        # Two stop points: the commanded one (our point moving at u) and the REAL drone's
        # (its own position and velocity). T7r2 dry runs: the guard removed the command's
        # velocity toward the fence, the command then ramped up again (its own stop point
        # looked safe at the low commanded speed) while the drone still flew 3.6 m/s toward
        # the corridor-exit corner, and it touched the fence.
        starts = [((self.g[0], self.g[1]), (u[0], u[1]))]
        t = self.drone.telemetry() if hasattr(self.drone, "telemetry") else None
        if t is not None and getattr(t, "vx", None) is not None:
            starts.append(((t.x, t.y), (t.vx, t.vy)))
        out = list(u)
        for i, ((x0, y0), (vx, vy)) in enumerate(starts):
            s = math.hypot(vx, vy)
            if s < 0.3:
                continue
            react = self.lag_s + (self.fence_react_s if i == 1 else 0.0)
            ai = a if i == 0 or not self.fence_real_decel_mps2 else min(a, self.fence_real_decel_mps2)
            reach = s * s / (2.0 * ai) + s * react + 1.0
            px, py = x0 + vx / s * reach, y0 + vy / s * reach
            # (a stop point back INSIDE, round a corner, still counts if the way there crosses a side)
            inward = _crossed_side_inward(f, (x0, y0), (px, py))
            if inward is None and f.depth(px, py) >= m:
                continue
            if inward is None:
                qx, qy = f.push_inside(px, py, m + 0.5)
                dx, dy = qx - px, qy - py
                n = math.hypot(dx, dy)
                if n < 1e-9:
                    continue
                dx, dy = dx / n, dy / n               # inward direction at the stop point
            else:
                # The straight line to the stop point CROSSES a fence side: that side's inward
                # direction (at the corridor-exit corner the NEAREST side is the other one, and
                # moving away from it was judged "inward" while the drone left the forest).
                dx, dy = inward
            along = out[0] * dx + out[1] * dy
            if along < 0:
                out = [out[0] - along * dx, out[1] - along * dy, out[2]]
        if out[:2] == list(u[:2]):
            return u
        self.stats["fence_guard"] = self.stats.get("fence_guard", 0) + 1
        return out

    def send(self, x, y, z, velocity=None, acceleration=None):
        """One request: be at (x, y, z) moving at `velocity` (None: stop there), with
        `acceleration` as feed-forward (our routes give it; it is capped like the rest)."""
        with self._lock:
            if self.taken_over:
                return Result(True, "ignored: the harness has taken over (breach stop)")
            return self._send(x, y, z, velocity, acceleration)

    def _send(self, x, y, z, velocity, acceleration):
        now = self.clock()
        dt = self._start(now)
        self.last_t = now
        if self._leash(now, dt):
            dt = 0.0                      # g, u are the drone's state NOW: do not move them on
        vr = list(velocity) if velocity is not None else [0.0, 0.0, 0.0]
        ar = list(acceleration[:2]) if acceleration is not None else [0.0, 0.0]
        # Horizontal: requested velocity + a correction toward the requested point (planned
        # with half the acceleration, leaving room for the smooth_s easing).
        # (Compared with where our point is NOW, i.e. moved on by u over dt.)
        gx, gy, gz = (self.g[i] + self.u[i] * dt for i in range(3))
        ex, ey = x - gx, y - gy
        e = math.hypot(ex, ey)
        c = sqrt_controller(e, self.gain, 0.5 * self.accel) if e > 1e-6 else 0.0
        want = [vr[0] + (c * ex / e if e > 1e-6 else 0.0), vr[1] + (c * ey / e if e > 1e-6 else 0.0)]
        ez = z - gz
        cz = math.copysign(sqrt_controller(abs(ez), self.gain, self.v_accel), ez)
        want.append(vr[2] + cz)
        if math.hypot(*want[:2]) > self.h_max + 1e-6 or abs(want[2]) > self.v_max + 1e-6:
            self.stats["limited"] += 1
        return self._move(want, dt, ar)

    def brake(self):
        """A hold (D28 b): slow down at accel_mps2 to a stop, wherever that is."""
        with self._lock:
            if self.taken_over:
                return Result(True, "ignored: the harness has taken over (breach stop)")
            return self._brake()

    def _brake(self):
        now = self.clock()
        dt = self._start(now)
        self.last_t = now
        if self._leash(now, dt):          # T6e: brake from what the drone really does
            dt = 0.0
        self.stats["brakes"] += 1
        if math.hypot(self.u[0], self.u[1]) < 0.05:
            # Stopped: hold where the drone actually is, never pull it back to a point it
            # overshot while braking (that point is toward whoever is behind us).
            t = self.drone.telemetry()
            self.g[0], self.g[1] = t.x, t.y
        return self._move([0.0, 0.0, 0.0], dt, brake=True)

    def finish(self):
        """End of a move (the command is already almost at rest): one last target at the
        commanded point with exactly zero velocity, so nothing creeps on while we wait."""
        with self._lock:
            if self.taken_over:
                return Result(True, "ignored: the harness has taken over (breach stop)")
            return self._finish()

    # ----- the harness's breach stop (T6g: acts at once) -------------------------------------
    def take_over(self):
        """From now on only the harness commands this drone: re-anchor on the real drone
        (position; velocity never faster than ours, D31 d) with the NORMAL limits, so the
        brake starts from where the drone really is. Waits only for an agent call already
        in progress (one target, milliseconds)."""
        with self._lock:
            self.taken_over = True
            self.reset_limits()
            if self.g is None:
                self._start(self.clock())
            self.reanchor()

    def harness_brake(self):
        with self._lock:
            return self._brake()

    def harness_finish(self):
        with self._lock:
            return self._finish()

    def _finish(self):
        now = self.clock()
        self._start(now)
        self.last_t = now
        self.u = [0.0, 0.0, 0.0]
        return self.drone.send_target(self.g[0], self.g[1], self.g[2], self.heading,
                                      velocity=(0.0, 0.0, 0.0), acceleration=(0.0, 0.0, 0.0))

    def reanchor(self):
        """D29 (b), task T6d: move the commanded point and velocity (horizontal only) to where
        the drone really is and how fast it really moves, from its own telemetry. Used at
        every sweep turn, so the autopilot is never left with a position error to catch up
        on by itself (T6c: 0.5 m past a turn -> 9.865 m/s in the kit log). Nothing is sent
        here; the next send() starts from this point.
        T6g (D31 d): the velocity is the drone's direction of travel, but never faster than
        what we were commanding (no ratchet: a drone that overshoots our speed is told to
        slow back down, its overshoot is not copied into our command). The next send()
        starts from exactly here (dt = 0, the T6e note on D29's turn re-anchor).
        Returns the horizontal distance (m) the commanded point moved."""
        with self._lock:
            t = self.drone.telemetry()
            if self.g is None or self.u is None:
                self._start(self.clock())
                return 0.0
            moved = math.hypot(self.g[0] - t.x, self.g[1] - t.y)
            cap = self.h_max
            if self.no_ratchet:
                cap = min(cap, math.hypot(self.u[0], self.u[1]))
            self.g[0], self.g[1] = t.x, t.y
            self.u[0], self.u[1] = _clamp_norm([t.vx, t.vy], cap)
            self._cap_3d()
            self.last_t = self.clock()
            self._zero_dt = True
            return moved

    def _cap_3d(self):
        """T9-132 (plain bug, dry batch b015 s3/s10): a re-anchor (leash, turn) or a fresh start
        took the drone's horizontal speed (capped at 10 m/s horizontally) and KEPT the vertical
        command; the next send went out with dt = 0, so _move's 3D cap never saw it: 10.22 m/s
        commanded in 3D (9.77 horizontal + 3.0 down, a spare coming down beside its worker) and
        10.007 (10.0 + 0.38). Here the commanded velocity is scaled back to limit_3d at once."""
        if self.limit_3d is None or self.u is None:
            return
        n3 = math.sqrt(sum(c * c for c in self.u))
        if n3 > self.limit_3d:
            self.u = [c * self.limit_3d / n3 for c in self.u]

    def log_fields(self):
        """The commanded point and velocity, for telemetry.csv (empty before the first)."""
        if self.g is None:
            return {}
        return {"cmd_x": self.g[0], "cmd_y": self.g[1], "cmd_z": self.g[2],
                "cmd_vx": self.u[0], "cmd_vy": self.u[1], "cmd_vz": self.u[2]}

    def velocity(self):
        """The commanded velocity now (what we are trying to fly)."""
        return tuple(self.u) if self.u is not None else (0.0, 0.0, 0.0)


@dataclass
class Result:
    """What every command returns: ok (True/False) and a reason in plain English."""
    ok: bool
    reason: str = ""

    def __bool__(self):
        return self.ok


@dataclass
class Telemetry:
    """A snapshot of one drone's latest telemetry (all from its own autopilot)."""
    x: float = math.nan            # ENU position, metres
    y: float = math.nan
    z: float = math.nan
    vx: float = math.nan           # ENU velocity, m/s
    vy: float = math.nan
    vz: float = math.nan
    heading_deg: float = math.nan  # 0 = north, 90 = east
    armed: bool = False
    mode: str = "UNKNOWN"
    gps_time_s: float = None       # SYSTEM_TIME.time_unix_usec in seconds (None until GPS has time)
    boot_time_s: float = None      # time_boot_ms in seconds (autopilot clock, runs on sim time)
    heartbeat_age_s: float = None  # sim seconds since the last autopilot heartbeat
    sim_time_s: float = None       # this drone's simulation clock (see Drone.sim_time)

    @property
    def speed(self):
        return math.sqrt(self.vx ** 2 + self.vy ** 2 + self.vz ** 2)


# ---------------------------------------------------------------------------
# One drone.
# ---------------------------------------------------------------------------
class Drone:
    """Handle for one drone: its own telemetry cache and its own commands."""

    def __init__(self, info, cfg, geofence, motion):
        self.info = info
        self.name = info.name
        self._cfg = cfg                       # the 'fleet' block of mission.yaml
        self._fence = geofence
        self.motion = motion                  # how horizontal legs are flown
        self._lock = threading.Lock()         # protects the telemetry cache
        self._send_lock = threading.Lock()    # one sender at a time on the link
        self._t = Telemetry()
        self._hb_clock = None                 # our sim clock at the last heartbeat
        self._last_rx_wall = None             # wall time of the last message (link guard)
        self._clock_wall = None               # wall time the newest boot-clock value arrived
        self._gps_pair = None                 # (GPS time, boot time) of the last SYSTEM_TIME
        self.clock_offset_s = 0.0             # boot clock minus the common clock (Fleet.sync_clocks)
        self._statustext = deque(maxlen=10)   # the autopilot's recent text messages
        self._acks = {}                       # command id -> latest COMMAND_ACK result
        self._params = {}                     # autopilot parameter name -> last PARAM_VALUE (D64)
        # Recent position samples (boot time, x, y, z, vx, vy, vz, heading), so a camera
        # frame can be matched with where the drone was at that frame's time (pose_at).
        self._history = deque(maxlen=int(cfg.get("history_s", 10) * cfg["telemetry_rate_hz"]))
        self._m = None
        self._stop = threading.Event()
        self._thread = None

    # ----- connection and reader thread -----------------------------------
    def connect(self):
        """Open the MAVLink link, wait for a heartbeat, ask for telemetry and
        start the reader thread. Before the first heartbeat there is no sim
        clock yet, so this one wait is in wall seconds."""
        try:
            self._m = mavutil.mavlink_connection(self.info.endpoint, source_system=250)
        except Exception as exc:
            return Result(False, f"{self.name}: cannot open {self.info.endpoint}: {exc}")
        hb = self._m.wait_heartbeat(timeout=self._cfg["connect_timeout_s"])
        if hb is None:
            return Result(False, f"{self.name}: no heartbeat on {self.info.endpoint}")
        if self._m.target_system != self.info.sysid:
            return Result(False, f"{self.name}: heartbeat from system {self._m.target_system}, "
                                 f"manifest says {self.info.sysid}")
        interval_us = int(1e6 / self._cfg["telemetry_rate_hz"])
        for msg_id in (MAV.MAVLINK_MSG_ID_LOCAL_POSITION_NED, MAV.MAVLINK_MSG_ID_ATTITUDE,
                       MAV.MAVLINK_MSG_ID_SYSTEM_TIME):
            self._command(MAV.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, interval_us)
        self._thread = threading.Thread(target=self._reader, name=f"rx-{self.name}", daemon=True)
        self._thread.start()
        # Wait (wall clock, still no sim clock) until the cache has a position, a clock
        # and a heartbeat (before that, 'armed' and 'mode' would only be defaults).
        deadline = time.time() + self._cfg["connect_timeout_s"]
        while time.time() < deadline:
            t = self.telemetry()
            if t.sim_time_s is not None and not math.isnan(t.x) and t.heartbeat_age_s is not None:
                return Result(True, f"{self.name}: connected")
            time.sleep(0.2)
        return Result(False, f"{self.name}: no position/clock/heartbeat telemetry received")

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)
        if self._m:
            self._m.close()

    def _reader(self):
        while not self._stop.is_set():
            try:
                msg = self._m.recv_match(blocking=True, timeout=0.5)
            except Exception:          # a broken link shows up as a stale cache
                time.sleep(0.5)
                continue
            if msg is not None and msg.get_srcSystem() == self.info.sysid:
                self._handle(msg)

    def _handle(self, msg):
        kind = msg.get_type()
        with self._lock:
            self._last_rx_wall = time.time()
            t = self._t
            if kind == "LOCAL_POSITION_NED":
                # Heading comes from ATTITUDE; it's stored with each position sample below.
                t.x, t.y, t.z = ned_to_enu(msg.x, msg.y, msg.z)
                t.vx, t.vy, t.vz = ned_to_enu(msg.vx, msg.vy, msg.vz)
                t.boot_time_s = msg.time_boot_ms / 1000.0
                self._history.append((t.boot_time_s, t.x, t.y, t.z, t.vx, t.vy, t.vz, t.heading_deg))
            elif kind == "ATTITUDE":
                t.heading_deg = heading_from_yaw_rad(msg.yaw)
                t.boot_time_s = msg.time_boot_ms / 1000.0
            elif kind == "SYSTEM_TIME":
                t.boot_time_s = msg.time_boot_ms / 1000.0
                # 0 means "the GPS has no time yet".
                t.gps_time_s = msg.time_unix_usec / 1e6 if msg.time_unix_usec else None
                if t.gps_time_s:
                    self._gps_pair = (t.gps_time_s, t.boot_time_s)
            elif kind == "HEARTBEAT":
                # Only the autopilot's heartbeat (component 1), not the gimbal's.
                if msg.get_srcComponent() != 1 or msg.type == MAV.MAV_TYPE_GCS:
                    return
                t.armed = bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)
                t.mode = MODE_NAME.get(msg.custom_mode, f"MODE{msg.custom_mode}")
                self._hb_clock = self._clock_locked()
            elif kind == "COMMAND_ACK":
                self._acks[msg.command] = msg.result
            elif kind == "STATUSTEXT":
                self._statustext.append(msg.text)
            elif kind == "PARAM_VALUE":
                pid = msg.param_id.decode() if isinstance(msg.param_id, bytes) else str(msg.param_id)
                self._params[pid.rstrip("\x00")] = float(msg.param_value)
            if kind in ("LOCAL_POSITION_NED", "ATTITUDE", "SYSTEM_TIME"):   # boot clock updated
                self._clock_wall = self._last_rx_wall
            t.sim_time_s = self._clock_locked()

    # ----- clock -------------------------------------------------------------
    def _clock_locked(self):
        """This drone's simulation clock in seconds (call with the lock held).

        clock_source "boot" (default): the autopilot's boot clock, time_boot_ms.
        In this simulator every autopilot runs in lock-step with Gazebo, so it
        advances at simulation rate and all drones agree (measured in T3).
        clock_source "gps": GPS time (SYSTEM_TIME.time_unix_usec). It also runs at
        simulation rate, but T3 found each drone's GPS clock starts from a
        different value (about 3 s apart), so it is kept for logging only.
        """
        if self._cfg.get("clock_source", "boot") == "gps":
            return self._t.gps_time_s
        return self._t.boot_time_s

    def sim_time(self):
        """This drone's simulation time in seconds (None before the first message).
        Raw: its own autopilot clock. For anything compared BETWEEN drones (message
        times, latency, logs) use common_time()."""
        with self._lock:
            return self._clock_locked()

    def common_time(self):
        """This drone's clock on the mission's COMMON clock: its boot clock minus the
        offset measured at start (Fleet.sync_clocks, SPEC 2). Our stand-in for
        GPS-synchronised clocks (FAQ Q29)."""
        with self._lock:
            now = self._clock_locked()
            return None if now is None else now - self.clock_offset_s

    def clock_sample(self):
        """(raw clock, wall time it arrived) - used only to measure clock offsets."""
        with self._lock:
            return self._clock_locked(), self._clock_wall

    def gps_time_now(self):
        """The drone's GPS time (SYSTEM_TIME) now, moved forward from the last SYSTEM_TIME
        message by the boot clock. FOR LOGGING ONLY (CLAUDE.md rule 11): GPS clocks of
        different drones start seconds apart (T3), so never compare or decide with it."""
        with self._lock:
            if self._gps_pair is None or self._t.boot_time_s is None:
                return None
            gps, boot = self._gps_pair
            return gps + (self._t.boot_time_s - boot)

    # ----- telemetry ---------------------------------------------------------
    def telemetry(self):
        """A copy of the latest telemetry (safe to keep and read)."""
        with self._lock:
            snap = Telemetry(**self._t.__dict__)
            now = self._clock_locked()
            if now is not None and self._hb_clock is not None:
                snap.heartbeat_age_s = now - self._hb_clock
            return snap

    def pose_at(self, t, wait_wall_s=0.5):
        """Where this drone was at its own sim time t, from its telemetry history.

        Returns (x, y, z, heading_deg, gap_s) or None. Positions are interpolated
        between the two samples around t. gap_s is the time from t to the nearest
        sample actually used (logged per detection, task T4). If t is newer than the
        newest sample, waits up to wait_wall_s for one to arrive, then extrapolates
        with the last velocity (gap_s then says how far)."""
        deadline = time.time() + wait_wall_s
        while True:
            with self._lock:
                hist = list(self._history)
            if not hist:
                return None
            if hist[-1][0] >= t or time.time() >= deadline:
                break
            time.sleep(0.01)
        if t < hist[0][0]:
            return None                       # older than the history we keep
        if t >= hist[-1][0]:                  # extrapolate from the newest sample
            bt, x, y, z, vx, vy, vz, hd = hist[-1]
            dt = t - bt
            return x + vx * dt, y + vy * dt, z + vz * dt, hd, dt
        for a, b in zip(hist, hist[1:]):      # interpolate between a and b
            if a[0] <= t <= b[0]:
                span = b[0] - a[0]
                f = (t - a[0]) / span if span > 0 else 0.0
                x, y, z = (a[i] + f * (b[i] - a[i]) for i in (1, 2, 3))
                return x, y, z, b[7], min(t - a[0], b[0] - t)
        return None

    def recent_messages(self):
        """The autopilot's last few text messages (useful in failure reasons)."""
        with self._lock:
            return list(self._statustext)

    # ----- sending -----------------------------------------------------------
    def _command(self, command, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        with self._lock:
            self._acks.pop(command, None)
        with self._send_lock:
            self._m.mav.command_long_send(self.info.sysid, 1, command, 0,
                                          p1, p2, p3, p4, p5, p6, p7)

    def _ack(self, command):
        with self._lock:
            return self._acks.get(command)

    def _wait(self, done, timeout_s, what, resend=None):
        """Wait until done() is true, in SIMULATED seconds.

        resend() (if given) is called at once and then every retry_every_s sim
        seconds until done. Fails if timeout_s sim seconds pass, or if nothing at
        all arrives from the drone for link_lost_wall_s wall seconds (a frozen
        link would otherwise also freeze this drone's clock)."""
        start = self.sim_time()
        last_send = None
        while True:
            if done():
                return Result(True, f"{self.name}: {what}: done")
            now = self.sim_time()
            with self._lock:
                silent = time.time() - (self._last_rx_wall or 0)
            if silent > self._cfg["link_lost_wall_s"]:
                return Result(False, f"{self.name}: {what}: no telemetry for {silent:.0f} wall s (link lost?)")
            if now - start > timeout_s:
                hint = "; ".join(self.recent_messages()[-3:])
                return Result(False, f"{self.name}: {what}: not done after {timeout_s:g} sim s"
                                     + (f" (autopilot said: {hint})" if hint else ""))
            if resend and (last_send is None or now - last_send >= self._cfg["retry_every_s"]):
                resend()
                last_send = now
            time.sleep(self._cfg["poll_wall_s"])

    # ----- autopilot parameters (D64: the climb speed limit, set at run time over MAVLink) --------
    def get_param(self, name, timeout_s=10.0):
        """Read one autopilot parameter (PARAM_REQUEST_READ -> PARAM_VALUE). Returns its value, or
        None if no answer came in timeout_s sim seconds."""
        with self._lock:
            self._params.pop(name, None)

        def ask():
            with self._send_lock:
                self._m.mav.param_request_read_send(self.info.sysid, 1, name.encode(), -1)
        r = self._wait(lambda: name in self._params, timeout_s, f"read {name}", resend=ask)
        with self._lock:
            return self._params.get(name) if r else None

    def set_param(self, name, value, timeout_s=10.0):
        """Set one autopilot parameter (PARAM_SET); done when the autopilot answers with that value
        (PARAM_VALUE). Not a kit file: the change lives in this autopilot's memory for this run."""
        value = float(value)
        with self._lock:
            self._params.pop(name, None)

        def send():
            with self._send_lock:
                self._m.mav.param_set_send(self.info.sysid, 1, name.encode(), value,
                                           MAV.MAV_PARAM_TYPE_REAL32)
        return self._wait(lambda: abs(self._params.get(name, math.inf) - value) < 1e-3, timeout_s,
                          f"set {name}={value:g}", resend=send)

    # ----- commands ----------------------------------------------------------
    def set_mode(self, mode):
        """Switch flight mode ("GUIDED" or "LAND") and wait until the drone reports it."""
        if mode not in MODE_NUMBER:
            return Result(False, f"{self.name}: mode {mode} is not allowed by this library")
        return self._wait(lambda: self.telemetry().mode == mode, self._cfg["mode_timeout_s"],
                          f"set mode {mode}",
                          resend=lambda: self._command(MAV.MAV_CMD_DO_SET_MODE,
                                                       MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                                       MODE_NUMBER[mode]))

    def set_guided(self):
        return self.set_mode("GUIDED")

    def arm(self):
        """Arm the motors. ArduPilot refuses until its position estimate has
        settled (about 35 sim s after start), so we keep asking until it agrees."""
        return self._wait(lambda: self.telemetry().armed, self._cfg["arm_timeout_s"], "arm",
                          resend=lambda: self._command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1))

    def force_disarm(self):
        """T7r2 kill switch (test only, task 2.7): stop the motors IN THE AIR, like a motor
        failure (MAV_CMD_COMPONENT_ARM_DISARM with the force code 21196). The drone falls.
        Never used by the mission itself; only the harness's kill switch calls it."""
        self._command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)
        return Result(True, f"{self.name}: force disarm sent")

    def set_speed(self, speed_mps):
        """Set the horizontal speed used for go-to targets (ArduPilot's default is 5 m/s)."""
        def accepted():
            return self._ack(MAV.MAV_CMD_DO_CHANGE_SPEED) == MAV.MAV_RESULT_ACCEPTED
        return self._wait(accepted, self._cfg["mode_timeout_s"], f"set speed {speed_mps:g} m/s",
                          resend=lambda: self._command(MAV.MAV_CMD_DO_CHANGE_SPEED, 1, speed_mps, -1))

    def takeoff(self, altitude_m):
        """Climb straight up to altitude_m (ENU z, metres above the ground).
        The drone must be in GUIDED and armed. Done when within climb_tolerance_m."""
        t = self.telemetry()
        if t.mode != "GUIDED" or not t.armed:
            return Result(False, f"{self.name}: take-off needs GUIDED and armed (mode {t.mode}, armed {t.armed})")
        bad = self._fence.violation(t.x, t.y, altitude_m)
        if bad:
            return Result(False, f"{self.name}: take-off refused, {bad}")
        # The take-off height is measured from home, which the autopilot sets on the pad.
        above_home = altitude_m - self.info.spawn_enu[2]
        tol = self._cfg["climb_tolerance_m"]
        return self._wait(lambda: self.telemetry().z >= altitude_m - tol,
                          self._cfg["takeoff_timeout_s"], f"take off to {altitude_m:g} m",
                          resend=lambda: self._command(MAV.MAV_CMD_NAV_TAKEOFF, p7=above_home))

    def point_camera_down(self):
        """Point the gimbal camera straight down (kit manual section 5.2).
        Done when the autopilot accepts the command."""
        pitch = self._cfg["gimbal_pitch_deg"]

        def accepted():
            return self._ack(MAV.MAV_CMD_DO_MOUNT_CONTROL) == MAV.MAV_RESULT_ACCEPTED
        return self._wait(accepted, self._cfg["mode_timeout_s"], "camera down",
                          resend=lambda: self._command(MAV.MAV_CMD_DO_MOUNT_CONTROL, pitch, 0, 0, 0, 0, 0,
                                                       MAV.MAV_MOUNT_MODE_MAVLINK_TARGETING))

    def send_target(self, x, y, z, heading_deg, velocity=None, acceleration=None):
        """Send ONE position target (ENU metres, heading in degrees), optionally with a
        velocity feed-forward (vx, vy, vz in ENU m/s) and, with it, an acceleration
        feed-forward (ENU m/s^2). Does not wait. Called at 5 Hz by the sweep.
        Refuses targets outside the geofence."""
        bad = self._fence.violation(x, y, z)
        if bad:
            return Result(False, f"{self.name}: target refused, {bad}")
        n, e, d = enu_to_ned(x, y, z)
        an = ae = ad = 0
        if velocity is None:
            mask, vn, ve, vd = MASK_POS_YAW, 0, 0, 0
        else:
            mask = MASK_POS_VEL_YAW
            vn, ve, vd = enu_to_ned(*velocity)
            if acceleration is not None:
                mask = MASK_POS_VEL_ACC_YAW
                an, ae, ad = enu_to_ned(*acceleration)
        with self._send_lock:
            self._m.mav.set_position_target_local_ned_send(
                0, self.info.sysid, 1, MAV.MAV_FRAME_LOCAL_NED, mask,
                n, e, d, vn, ve, vd, an, ae, ad, yaw_rad_from_heading(heading_deg), 0)
        return Result(True, f"{self.name}: target sent")

    def distance_to(self, x, y, z):
        t = self.telemetry()
        return math.dist((t.x, t.y, t.z), (x, y, z))

    def arrived(self, x, y, z, tolerance_m=None):
        """True when within tolerance_m of (x, y, z) and nearly stopped."""
        tol = self._cfg["arrive_tolerance_m"] if tolerance_m is None else tolerance_m
        t = self.telemetry()
        return (math.dist((t.x, t.y, t.z), (x, y, z)) <= tol
                and t.speed <= self._cfg["arrive_speed_mps"])

    def goto(self, x, y, z, heading_deg, velocity=None, tolerance_m=None, timeout_s=None):
        """Position-only move to (x, y, z), waiting until there (sim-time timeout).
        ONLY for vertical moves and small corrections: the autopilot picks its own
        speed for these (about 10 m/s, T4b), so anything more than
        goto_max_horizontal_m sideways is refused; use fly_to() for that."""
        t = self.telemetry()
        sideways = math.dist((t.x, t.y), (x, y))
        if not sideways <= self._cfg["goto_max_horizontal_m"]:     # also refuses NaN (no position yet)
            return Result(False, f"{self.name}: go-to refused: {sideways:.1f} m sideways "
                                 f"(> {self._cfg['goto_max_horizontal_m']:g} m); use fly_to")
        first = self.send_target(x, y, z, heading_deg, velocity)
        if not first:
            return first
        if self.telemetry().mode != "GUIDED":
            return Result(False, f"{self.name}: go-to needs GUIDED (mode {self.telemetry().mode})")
        return self._wait(lambda: self.arrived(x, y, z, tolerance_m),
                          timeout_s or self._cfg["goto_timeout_s"],
                          f"go to ({x:.0f}, {y:.0f}, {z:.0f})",
                          resend=lambda: self.send_target(x, y, z, heading_deg, velocity))

    def change_altitude(self, z, heading_deg, timeout_s=None):
        """Climb or descend straight up/down to z where the drone is now. Vertical
        speed is the autopilot's (2.5 m/s up, 1.5 m/s down), slow by design."""
        t = self.telemetry()
        return self.goto(t.x, t.y, z, heading_deg, timeout_s=timeout_s)

    def follow_route(self, route, z, heading_deg, tolerance_m=None, settle_s=None):
        """Fly a planned horizontal route at height z (SPEC 5: target position, velocity
        and acceleration sent every 1/rate_hz SIMULATED seconds). Done when the route
        has ended and the drone is within tolerance_m of its end point and nearly
        stopped; fails if that takes more than settle_s sim seconds after the end."""
        tick = 1.0 / self.motion.rate_hz
        settle = self._cfg["route_settle_s"] if settle_s is None else settle_s
        end_x, end_y = route.segments[-1].end
        t0 = self.sim_time()
        next_tick = t0
        while True:
            now = self.sim_time()
            tau = now - t0
            if tau >= route.duration and self.arrived(end_x, end_y, z, tolerance_m):
                return Result(True, f"{self.name}: route to ({end_x:.0f}, {end_y:.0f}, {z:.0f}): done")
            if tau > route.duration + settle:
                return Result(False, f"{self.name}: route to ({end_x:.0f}, {end_y:.0f}, {z:.0f}): "
                                     f"not there {settle:g} sim s after the route ended")
            with self._lock:
                silent = time.time() - (self._last_rx_wall or 0)
            if silent > self._cfg["link_lost_wall_s"]:
                return Result(False, f"{self.name}: route: no telemetry for {silent:.0f} wall s (link lost?)")
            if now >= next_tick:
                x, y, vx, vy, ax, ay, _i, _cruise = route.ref(tau)
                r = self.send_target(x, y, z, heading_deg, velocity=(vx, vy, 0.0),
                                     acceleration=(ax, ay, 0.0))
                if not r:
                    return r
                next_tick += tick
                if next_tick < now:            # fell behind: don't send a burst
                    next_tick = now + tick
            time.sleep(self._cfg["poll_wall_s"])

    def fly_to(self, x, y, z, heading_deg, tolerance_m=None):
        """Fly a straight horizontal leg to (x, y) at height z on our smoothed route
        (never faster than the cruise speed in mission.yaml). The drone must already
        be at about height z: change height first with change_altitude()."""
        if self.telemetry().mode != "GUIDED":
            return Result(False, f"{self.name}: fly_to needs GUIDED (mode {self.telemetry().mode})")
        t = self.telemetry()
        if not abs(t.z - z) <= self._cfg["fly_to_height_tolerance_m"]:
            return Result(False, f"{self.name}: fly_to at {z:g} m refused: drone is at {t.z:.1f} m; "
                                 f"change altitude first")
        bad = self._fence.violation(x, y, z)
        if bad:
            return Result(False, f"{self.name}: fly_to refused, {bad}")
        return self.follow_route(leg_route((t.x, t.y), (x, y), self.motion), z, heading_deg, tolerance_m)

    def land_at_spawn(self):
        """Come home: fly to this drone's OWN pad (from the manifest) at the current
        altitude on our route, then switch to LAND (straight down) and wait until the
        autopilot disarms."""
        sx, sy, _ = self.info.spawn_enu
        t = self.telemetry()
        r = self.fly_to(sx, sy, t.z, t.heading_deg, tolerance_m=self._cfg["land_align_tolerance_m"])
        if not r:
            return Result(False, f"{self.name}: land: could not reach the pad ({r.reason})")
        r = self.set_mode("LAND")
        if not r:
            return r
        return self.wait_disarmed()

    def wait_disarmed(self, timeout_s=None):
        """Wait until the autopilot reports disarmed (it disarms by itself after landing)."""
        return self._wait(lambda: not self.telemetry().armed,
                          timeout_s or self._cfg["land_timeout_s"], "landed and disarmed")


# ---------------------------------------------------------------------------
# The whole fleet.
# ---------------------------------------------------------------------------
class Fleet:
    """All drones in the manifest, each with its own MAVLink link."""

    def __init__(self, manifest, cfg):
        """manifest: the manifest dictionary; cfg: the whole mission.yaml dictionary."""
        self.vehicles = parse_manifest(manifest)
        self.geofence = fence_from_config(cfg)
        self.motion = Motion.from_config(cfg)
        self._drones = {v.name: Drone(v, cfg["fleet"], self.geofence, self.motion) for v in self.vehicles}

    @classmethod
    def from_config(cls, cfg):
        return cls(load_manifest(cfg["manifest"]), cfg)

    @property
    def names(self):
        """Drone names in fleet order (as in the manifest)."""
        return [v.name for v in self.vehicles]

    def drone(self, name):
        """The per-drone handle. This is what an agent gets."""
        return self._drones[name]

    def connect_all(self):
        """Connect to every drone (in parallel). Ok only if all connected."""
        results = {}

        def one(d):
            results[d.name] = d.connect()
        threads = [threading.Thread(target=one, args=(d,)) for d in self._drones.values()]
        for th in threads:
            th.start()
        for th in threads:
            th.join()
        failed = [r.reason for r in results.values() if not r]
        return Result(not failed, "; ".join(failed) if failed else f"{len(results)} drones connected")

    def sim_time(self):
        """The mission program's shared simulation clock: the latest COMMON time seen on
        any drone (SPEC section 2; the GCS has no autopilot of its own, it uses this)."""
        times = [d.common_time() for d in self._drones.values()]
        times = [t for t in times if t is not None]
        return max(times) if times else None

    def clock_differences(self, samples=10, gap_wall_s=0.1, min_advance_s=0.0, max_wall_s=0.0):
        """How far each drone's clock is from the first drone's at the same moment.

        Telemetry arrives at about 10 Hz of SIM time, so two cached clocks are not from the
        same instant. Each sample therefore moves every drone's newest clock value forward to
        one common wall instant, using the sim rate measured over the samples, and the
        median of the samples is returned: {name: seconds}, corrected=False gives raw boot
        clocks, corrected=True the common clocks.

        Decision 95 (T7r2 camera mission B, 23 Nov): at a real-time factor of 0.05 a 10 Hz
        stream is one message per ~2 s of WALL time, so over the 2 s of sampling the first
        drone's clock often did not move; the rate then fell back to 1.0 sim s per wall s and
        the ~1 s wall differences in when each drone's last message arrived became fake
        offsets of up to +-1 s (spread 1.89 s; every other run measured 0.00). Subtracting
        them put the drones' clocks 1.9 s apart, and two relays took two live relays for
        silent ones. Now: the rate is the median over ALL drones whose clock and arrival
        time both moved; sampling goes on (up to max_wall_s) until min_advance_s of sim time
        has passed; with no measurable rate nothing is extrapolated (rate 0: the error is
        then at most one message period, ~0.1 s, instead of a wall-clock gap)."""
        raw = []
        t_wall0 = time.monotonic()
        ref = self.names[0]
        while True:
            raw.append({n: d.clock_sample() for n, d in self._drones.items()})
            if len(raw) >= samples:
                b0, b1 = raw[0][ref][0], raw[-1][ref][0]
                moved = b0 is not None and b1 is not None and b1 - b0 >= min_advance_s
                if moved or time.monotonic() - t_wall0 >= max_wall_s:
                    break
            time.sleep(gap_wall_s)
        rate = self._sample_rate(raw)
        diffs = {n: [] for n in self.names}
        for snap in raw:
            wref = snap[ref][1]
            if wref is None or snap[ref][0] is None:
                continue
            at = {n: b + rate * (wref - w) for n, (b, w) in snap.items() if b is not None and w is not None}
            for n in at:
                diffs[n].append(at[n] - at[ref])
        out = {}
        for n, v in diffs.items():
            v.sort()
            out[n] = v[len(v) // 2] if v else None
        return out, rate

    @staticmethod
    def _sample_rate(raw):
        """Sim seconds per wall second over the samples: for each drone whose boot clock AND
        arrival wall time both moved between its first and last sample, (db / dw); the
        median of those. 0.0 when none moved (decision 95: never assume 1.0)."""
        rates = []
        for n in raw[0]:
            (b0, w0), (b1, w1) = raw[0][n], raw[-1][n]
            if None in (b0, w0, b1, w1) or b1 <= b0 or w1 <= w0:
                continue
            rates.append((b1 - b0) / (w1 - w0))
        rates.sort()
        return rates[len(rates) // 2] if rates else 0.0

    def sync_clocks(self, samples=20):
        """SPEC 2 offset correction: measure each drone's boot-clock offset from the first
        drone, once, at mission start. Afterwards common_time() of every drone agrees.
        Returns {name: offset_s} and the measured sim rate (real-time factor)."""
        offsets, rate = self.clock_differences(samples, min_advance_s=0.5, max_wall_s=60.0)
        for n, off in offsets.items():
            self._drones[n].clock_offset_s = off or 0.0
        return offsets, rate

    def common_clock_spread(self, samples=5):
        """Each drone's COMMON clock minus the first drone's, now (drift check, T5)."""
        raw, rate = self.clock_differences(samples, gap_wall_s=0.02)
        return {n: (v - self._drones[n].clock_offset_s if v is not None else None)
                for n, v in raw.items()}, rate

    def positions_for_radio(self):
        """ONLY radio.py MAY CALL THIS. It plays the role of physics (which radio links
        exist), so it may see every drone's position. Agents must never use it
        (SPEC section 5, honest autonomy). Returns {name: (x, y, z)} in ENU metres."""
        out = {}
        for name, d in self._drones.items():
            t = d.telemetry()
            out[name] = (t.x, t.y, t.z)
        return out

    def close(self):
        for d in self._drones.values():
            d.close()
