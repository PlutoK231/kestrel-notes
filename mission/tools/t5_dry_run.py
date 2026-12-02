#!/usr/bin/env python3
"""
t5_dry_run.py - run the T5 formation logic WITHOUT the simulator, for checking code.

Fake drones on a clock that runs `speedup` times faster than the wall clock. Since T6c they
fly like the real autopilot (mission/tools/fake_autopilot.py: finite acceleration and
braking, speed overshoot, the autopilot's own top speed); before, they jumped to every
target at once and so could never show a late brake or an overspeed. The real agents, radio, logs and
runner (t5_formation.main) are used unchanged. Nothing here is evidence of flight
behaviour; it only shows that the logic runs end to end.

    python3 -m mission.tools.t5_dry_run [speedup] [profile]   (default 10; no ROS needed)
    (profile t5b: the panel test flight settings; the panel runs at localhost:8080)
Writes a normal run folder (runs/<team>_T5_<time>/); delete it afterwards.
"""

import sys
import threading
import time

from mission.fleet import Motion, Result, Telemetry, parse_manifest
from mission.settings import REPO_ROOT, load_config
from mission.tools.fake_autopilot import FakeAutopilot
from mission.tools import t5_formation


class FakeClock:
    """The dry runs' simulation clock: 100 s + wall time x speedup.

    T7r2: max_step_wall_s (None = off) caps how much wall time may pass between two readings
    (any thread). On the owner's laptop (WSL) the WHOLE machine sometimes pauses for 1-2 s;
    a real simulator on that machine would pause too, but this clock ran on, so the fake
    drones flew on with their last command for 2-4 sim s and hit the fence (T7r2 dry runs,
    several runs at the same moment). With the cap, such a pause also pauses the fake world.
    Every absorbed pause is counted (stalls, stalled_wall_s) and reported in summary.json."""

    def __init__(self, speedup, max_step_wall_s=None):
        self.speedup, self.w0 = speedup, time.time()
        self.max_step = max_step_wall_s
        self._lock = threading.Lock()
        self._last_wall, self._sim = self.w0, 100.0
        self.stalls, self.stalled_wall_s = 0, 0.0

    def __call__(self):
        if self.max_step is None:
            return 100.0 + (time.time() - self.w0) * self.speedup
        with self._lock:
            now = time.time()
            dw = now - self._last_wall
            if dw > self.max_step:
                self.stalls += 1
                self.stalled_wall_s += dw - self.max_step
                dw = self.max_step
            self._sim += dw * self.speedup
            self._last_wall = now
            return self._sim


class FakeDrone:
    """A fake drone flown by FakeAutopilot (T6c: finite acceleration, braking, overshoot and
    the autopilot's own top speed, measured from T6b). Its physics is stepped forward to the
    fake clock's time whenever anyone looks at it or sends it something."""

    def __init__(self, info, clock, motion, fcfg, dcfg):
        self.info, self.name, self.clock, self.motion, self.fcfg, self.dcfg = info, info.name, clock, motion, fcfg, dcfg
        self.ap = FakeAutopilot(list(info.spawn_enu[:2]) + [0.19], dcfg)
        self.armed, self.mode = False, "STABILIZE"
        self.lock = threading.Lock()
        self.t = clock()
        # T6e: the real link is not instant. A target takes effect command_delay_s later, and
        # telemetry shows the drone as it was telemetry_delay_s ago (fake_drone block).
        self.cmd_delay = float(dcfg.get("command_delay_s", 0.0))
        self.tel_delay = float(dcfg.get("telemetry_delay_s", 0.0))
        self.pending = []                   # [(time it takes effect, target args)]
        # T6h (D34): fake_drone.stall - this drone ignores targets for a while, once (dry runs).
        st = dcfg.get("stall") or {}
        self.stall = st if st.get("drone") == self.name else None
        self.stall_until = None             # sim time the stall ends, once it has started
        self.history = []                   # [(time, position, velocity)] for the telemetry delay

    def _advance(self):
        """Step the physics up to now (call with the lock held)."""
        now, h = self.clock(), self.dcfg["physics_step_s"]
        if getattr(self, "falling", False):       # T7r2 kill switch: motors off, it falls
            while self.t < now and self.falling:
                dt = min(h, now - self.t)
                self.ap.v[2] -= 9.81 * dt
                for i in range(3):
                    self.ap.p[i] += self.ap.v[i] * dt
                self.t += dt
                if self.ap.p[2] <= 0.19:
                    self.ap.p[2], self.ap.v, self.falling = 0.19, [0.0, 0.0, 0.0], False
            self.t = now
            return
        if not self.armed:
            self.t = now
            return
        while self.t < now:
            while self.pending and self.pending[0][0] <= self.t:
                self.ap.set_target(*self.pending.pop(0)[1])
            dt = min(h, now - self.t)
            self.ap.step(dt)
            self.t += dt
            if self.tel_delay > 0:
                self.history.append((self.t, list(self.ap.p), list(self.ap.v)))
        if self.tel_delay > 0:
            while len(self.history) > 1 and self.history[1][0] <= now - self.tel_delay:
                self.history.pop(0)
        if self.mode == "LAND" and self.ap.p[2] <= 0.2:
            self.armed = False
            self.ap.v = [0.0, 0.0, 0.0]

    @property
    def p(self):
        with self.lock:
            self._advance()
            return list(self.ap.p)

    def telemetry(self):
        with self.lock:
            self._advance()
            (x, y, z), (vx, vy, vz) = self.ap.p, self.ap.v
            if self.tel_delay > 0 and self.armed and self.history:
                (x, y, z), (vx, vy, vz) = self.history[0][1], self.history[0][2]
        return Telemetry(x=x, y=y, z=z, vx=vx, vy=vy, vz=vz, heading_deg=0.0, armed=self.armed, mode=self.mode,
                         gps_time_s=1e9 + self.clock(), boot_time_s=self.clock(), sim_time_s=self.clock())

    def sim_time(self):
        return self.clock()

    common_time = sim_time

    def gps_time_now(self):
        return 1e9 + self.clock() + self.info.sysid      # GPS clocks differ between drones

    def _sleep(self, s):
        time.sleep(s / self.clock.speedup)

    def set_guided(self):
        self.mode = "GUIDED"
        return Result(True, "guided")

    def set_mode(self, mode):
        with self.lock:
            self._advance()
            self.mode = mode
            if mode == "LAND":
                self.pending = []           # a delayed target must not cancel LAND
                self.ap.land(self.dcfg["land_mps"])
        return Result(True, mode)

    def arm(self):
        with self.lock:
            self.armed = True
            self.t = self.clock()
            self.pending, self.history = [], []
            self.ap.set_target(self.ap.p)
        return Result(True, "armed")

    def _vertical(self, z):
        with self.lock:
            self._advance()
            self.pending = []
            self.ap.set_target([self.ap.p[0], self.ap.p[1], z])
        while abs(self.telemetry().z - z) > self.fcfg["climb_tolerance_m"]:
            self._sleep(0.1)
        return Result(True, f"at {z}")

    def takeoff(self, z):
        # D60 a (T9-112): the simulator's drone sits 5.1 s (median; p90 5.5) between the arm and
        # 1 m, the fake one 0.9 s (shakedown 4: 31 take-offs; b009: 89); the climb itself matches.
        # It waits takeoff_spinup_s on the ground first, so dry runs take off as late as the kit's.
        spin = float(self.dcfg.get("takeoff_spinup_s", 0.0))
        if spin > 0 and self.telemetry().z < 1.0:
            self._sleep(spin)
        return self._vertical(z)

    def change_altitude(self, z, heading_deg, timeout_s=None):
        return self._vertical(z)

    def point_camera_down(self):
        return Result(True, "camera")

    def stalled(self, z):
        """T6h (D34): True while this drone ignores targets (fake_drone.stall). The stall
        starts the first time, after sim time after_s, that it is sent a target above above_m;
        it hovers where it is for `seconds`."""
        if self.stall is None:
            return False
        now = self.clock()
        if self.stall_until is None and now >= self.stall["after_s"] and z > self.stall["above_m"]:
            self.stall_until = now + self.stall["seconds"]
            self.pending = []
            self.ap.set_target(list(self.ap.p))
        return self.stall_until is not None and now < self.stall_until

    def send_target(self, x, y, z, heading_deg, velocity=None, acceleration=None):
        with self.lock:
            self._advance()
            if self.stalled(z):
                return Result(True, "target (fake stall: ignored)")
            if self.cmd_delay > 0:
                self.pending.append((self.t + self.cmd_delay, ([x, y, z], velocity, acceleration)))
            else:
                self.ap.set_target([x, y, z], velocity, acceleration)
        return Result(True, "target")

    def force_disarm(self):
        """T7r2 kill switch: motors off in the air - the fake drone falls (gravity only)."""
        with self.lock:
            self._advance()
            self.armed, self.falling, self.pending = False, True, []
        return Result(True, "force disarm (fake: falling)")

    def wait_disarmed(self, timeout_s=None):
        # T9-113 (plain bug): with a time-out, as the real fleet's (mission/fleet.py, land_timeout_s).
        # Without one a fake drone that never disarmed kept a finished dry run alive for over an hour
        # (replay r001: b005_s5, b009_s2 printed "finished" and never exited)
        limit = float(timeout_s or self.fcfg.get("land_timeout_s", 300.0))
        t0 = self.clock()
        while self.telemetry().armed:
            if self.clock() - t0 > limit:
                return Result(False, f"not disarmed after {limit:.0f} sim s")
            self._sleep(0.2)
        return Result(True, "disarmed")


class FakeFleet:
    def __init__(self, manifest, cfg, speedup, max_step_wall_s=None):
        self.clock = FakeClock(speedup, max_step_wall_s)
        self.motion = Motion.from_config(cfg)
        self.vehicles = parse_manifest(manifest)
        self._d = {v.name: FakeDrone(v, self.clock, self.motion, cfg["fleet"], cfg["fake_drone"])
                   for v in self.vehicles}

    @property
    def names(self):
        return [v.name for v in self.vehicles]

    def drone(self, n):
        return self._d[n]

    def connect_all(self):
        return Result(True, f"{len(self._d)} fake drones")

    def sim_time(self):
        return self.clock()

    def sync_clocks(self, samples=20):
        return {n: 0.0 for n in self.names}, self.clock.speedup

    def common_clock_spread(self, samples=5):
        return {n: 0.0 for n in self.names}, self.clock.speedup

    def positions_for_radio(self):       # called only by radio.py (rule 12)
        return {n: tuple(d.p) for n, d in self._d.items()}

    def close(self):
        pass


def fake_manifest(cfg, n):
    """A manifest like the kit's, with n drones on pads x = -356, y = -15, -9, ..."""
    import json
    import os
    m = json.load(open(os.path.join(REPO_ROOT, "mission/tests/fixtures/manifest_4drones.json")))
    v0 = m["vehicles"][0]
    m["vehicles"] = []
    for i in range(n):
        v = json.loads(json.dumps(v0))
        v["name"], v["sysid"] = f"ardupilot_iris_gimbal_{i}", i + 1
        v["spawn"]["enu"][1] = -15.0 + 6.0 * i
        m["vehicles"].append(v)
    return m


if __name__ == "__main__":
    speedup = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    profile = sys.argv[2] if len(sys.argv) > 2 else None
    cfg = load_config()
    t = cfg["t5_formation"]
    manifest = fake_manifest(cfg, t["surveyors"] + t["relays"])
    sys.exit(t5_formation.main(cfg, manifest, FakeFleet(manifest, cfg, speedup), profile=profile))
