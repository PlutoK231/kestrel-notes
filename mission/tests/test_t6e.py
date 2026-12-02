"""
Tests for task T6e: the landing-phase breach and overspeed of the T6d night.

Step 1 found (docs/results/T6e.md): in the queue moves at the start of the landing phase,
the real drone sometimes braked harder than the speed governor asked (stop-and-go behind
the drone ahead). The governor did not notice: it kept moving its commanded point on at
its own speed, the point ran 5-10 m ahead of the drone, and the autopilot then chased it
at up to 11.6 m/s (kit log) although we never commanded more than 8.3 m/s. The follower
reached its safety hold at that speed, and its brake (again from the governor's own state,
not the drone's) could not stop it in time: 18-19 m.

1. The cause, reproduced: a governor without the leash + a drone that brakes harder than
   commanded for a moment -> the chase goes over 9.9 m/s. With the T6e leash: it doesn't.
2. The harness's test-mode breach stop: brake and hold through the governors, no LAND.
3. The fake drones' new model terms (command and telemetry delay) behave as described.
"""

import copy
import math
import threading
import time

from mission.fleet import SpeedGovernor, Telemetry, Result
from mission.tests.t6_config import load_t6_config
from mission.settings import load_config
from mission.tools.fake_autopilot import FakeAutopilot

CFG = load_t6_config()   # T7r2: the T6-era values (mission/tests/t6_config.py)
LIMIT = CFG["speed_limit_mps"]              # 9.9 (D18)


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class SimDrone:
    """A fake autopilot on a hand-stepped clock. `upset(t0, t1, decel)` makes the drone
    brake at `decel` m/s^2 between t0 and t1 whatever it is told (what the real autopilot
    did in the T6d night: about 4.5 m/s^2 while we asked for none)."""

    def __init__(self, clock, fake_cfg):
        self.clock = clock
        self.ap = FakeAutopilot([0.0, 0.0, 70.0], fake_cfg)
        self.upsets = []
        self.sent = []

    def telemetry(self):
        (x, y, z), (vx, vy, vz) = self.ap.p, self.ap.v
        return Telemetry(x=x, y=y, z=z, vx=vx, vy=vy, vz=vz, armed=True, mode="GUIDED")

    def send_target(self, x, y, z, heading_deg, velocity=None, acceleration=None):
        self.sent.append((self.clock(), (x, y, z), velocity))
        self.ap.set_target([x, y, z], velocity, acceleration)
        return Result(True, "sent")

    def run(self, dt):
        n = max(1, round(dt / 0.02))
        for _ in range(n):
            h = dt / n
            self.ap.step(h)
            t = self.clock.t
            for t0, t1, decel in self.upsets:
                if t0 <= t < t1:
                    sp = math.hypot(self.ap.v[0], self.ap.v[1])
                    if sp > 1e-6:
                        k = max(0.0, sp - decel * h) / sp
                        self.ap.v[0] *= k
                        self.ap.v[1] *= k
                        self.ap.a = [0.0, 0.0]
            self.clock.t += h


def fake_cfg_real_chase():
    """The fake drone, but chasing a runaway point as fast as the real one did (11.6 m/s in
    the T6d kit log) instead of stopping at 10.0."""
    c = dict(CFG["fake_drone"])
    assert c["chase_speed_mps"] >= 11.6
    return c


def make_gov(clock, drone, leash, no_ratchet=True):
    g = CFG["governor"]
    kw = dict(leash_m=g["leash_m"], leash_mps=g["leash_mps"], lag_s=g["lag_s"]) if leash else {}
    kw["no_ratchet"] = no_ratchet           # T6g (D31 d); False = the T6e re-anchor
    return SpeedGovernor(drone, clock, CFG["mission"]["speed_ceiling_mps"], CFG["accel_mps2"],
                         g["vertical_max_mps"], g["vertical_accel_mps2"], g["gain"], g["reset_after_s"],
                         CFG["fleet"]["route_smoothing_s"], **kw)


def fly_queue_move(leash):
    """A queue move like the night's: a smooth 7 m/s route along x (accelerate, cruise),
    and 3 s in, the drone brakes on its own at 4.5 m/s^2 for 1.2 s (seed 12, drone 11:
    7.4 -> 1.9 m/s between 915.9 and 917.1 s while we commanded 5.7). Returns (peak real
    speed after the upset, largest gap between our point and the drone, governor)."""
    clock = Clock()
    d = SimDrone(clock, fake_cfg_real_chase())
    d.upsets.append((3.0, 4.2, 4.5))
    gov = make_gov(clock, d, leash)
    v_route, a_route, x = 0.0, 2.0, 0.0
    peak, gap = 0.0, 0.0
    for _k in range(60):                              # 12 s at 5 Hz
        v_route = min(7.0, v_route + a_route * 0.2)
        x += v_route * 0.2
        gov.send(x, 0.0, 70.0, velocity=(v_route, 0.0, 0.0))
        d.run(0.2)
        if clock.t > 4.2:
            peak = max(peak, math.hypot(d.ap.v[0], d.ap.v[1]))
        gap = max(gap, math.hypot(gov.g[0] - d.ap.p[0], gov.g[1] - d.ap.p[1]))
    return peak, gap, gov


# ---------------------------------------------------------------------------
# 1. The cause (step 1) and the fix (step 2)
# ---------------------------------------------------------------------------
def test_without_leash_the_point_runs_ahead_and_the_chase_breaks_the_speed_limit():
    """Reproduces the night: the governor is open-loop, so after the upset its point is
    several metres ahead of the drone and the autopilot chases it above 9.9 m/s, although
    every velocity we sent was <= the ceiling."""
    peak, gap, gov = fly_queue_move(leash=False)
    assert gov.stats["max_cmd_h_mps"] <= CFG["mission"]["speed_ceiling_mps"] + 1e-9
    assert gap > 4.0, gap
    assert peak > LIMIT, peak


def test_leash_keeps_the_point_on_the_drone_and_the_speed_under_the_limit():
    peak, gap, gov = fly_queue_move(leash=True)
    assert gov.stats["leash"] >= 1
    assert gap < CFG["governor"]["leash_m"] + 1.5, gap
    assert peak <= LIMIT - 0.5, peak            # well under, not just under


def test_leash_does_not_fire_in_normal_flight():
    """A smooth route with no upset: the drone follows, the leash must stay quiet (it is a
    safety net, not a second controller)."""
    clock = Clock()
    d = SimDrone(clock, CFG["fake_drone"])
    gov = make_gov(clock, d, leash=True)
    v, x = 0.0, 0.0
    for k in range(150):                              # accelerate, cruise, brake to a stop
        a = 2.0 if k < 25 else (0.0 if k < 100 else -2.0)
        v = max(0.0, min(8.5, v + a * 0.2))
        x += v * 0.2
        gov.send(x, 0.0, 70.0, velocity=(v, 0.0, 0.0))
        d.run(0.2)
    assert gov.stats["leash"] == 0, gov.stats


def test_leash_reanchor_sends_the_drones_own_state():
    """On a re-anchor tick the target is the drone's own position and velocity (dt = 0),
    not moved on again by u x dt (that would put the point ahead of the drone).
    T6g: this is the T6e re-anchor (no_ratchet=False), kept as the comparison switch. With
    D31 d the velocity is never faster than the governor's own: test_t6g.py."""
    clock = Clock()
    d = SimDrone(clock, CFG["fake_drone"])
    gov = make_gov(clock, d, leash=True, no_ratchet=False)
    gov.send(0.0, 0.0, 70.0, velocity=(0.0, 0.0, 0.0))
    d.run(0.2)
    d.ap.p[0] += 10.0                                 # the drone is suddenly 10 m away
    d.ap.v[0] = 3.0
    gov.send(50.0, 0.0, 70.0, velocity=(8.0, 0.0, 0.0))
    _t, (x, y, _z), vel = d.sent[-1]
    assert gov.stats["leash"] == 1
    assert abs(x - d.ap.p[0]) < 1e-6 and abs(y - d.ap.p[1]) < 1e-6
    assert abs(vel[0] - 3.0) < 1e-6


def test_brake_starts_from_the_real_speed():
    """A hold's brake must start from what the drone really does: with the point 6 m
    ahead (the night), the leash re-anchors first, so the drone is not pulled forward."""
    clock = Clock()
    d = SimDrone(clock, fake_cfg_real_chase())
    gov = make_gov(clock, d, leash=True)
    d.ap.v = [9.0, 0.0, 0.0]
    gov.send(0.0, 0.0, 70.0, velocity=(9.0, 0.0, 0.0))
    gov.g[0] += 6.0                                    # the point has drifted ahead
    peak = 0.0
    for _k in range(40):
        gov.brake()
        d.run(0.2)
        peak = max(peak, math.hypot(d.ap.v[0], d.ap.v[1]))
    assert gov.stats["leash"] >= 1
    assert peak <= 9.0 + 0.5
    assert math.hypot(d.ap.v[0], d.ap.v[1]) < 0.5


def test_leash_values_come_from_config():
    g = CFG["governor"]
    gov = SpeedGovernor.from_config(SimDrone(Clock(), CFG["fake_drone"]), Clock(), CFG)
    assert (gov.leash_m, gov.leash_mps, gov.lag_s) == (g["leash_m"], g["leash_mps"], g["lag_s"])


# ---------------------------------------------------------------------------
# 2. The harness's breach stop (test mode): brake and hold, no LAND
# ---------------------------------------------------------------------------
class RunLog:
    def __init__(self):
        self.events = []

    def event(self, t, kind, **kw):
        self.events.append((t, kind, kw))


class _SleepClock:
    """A sim clock that moves ONLY when the code under test sleeps (sleep(s) = s x speedup sim
    seconds). T7r2 review 1: the breach-stop test below failed once (1 in 30 with 30 copies
    running at once: speed 0.517 > 0.5 after the hold). With the fake clock following the
    wall clock, a busy machine changed WHEN the brake commands landed in sim time, so the
    drone's speed at the test's reading varied around 0.50. This clock makes the test
    deterministic; its assertions are unchanged."""

    def __init__(self, t, speedup):
        self.t, self.speedup = t, speedup

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s * self.speedup


def test_breach_stop_brakes_and_holds_through_the_governor(monkeypatch):
    from mission.run import brake_and_hold
    from mission.tools.t5_dry_run import FakeFleet
    from mission.tools.t6a_dry_run import kit_manifest
    import types
    cfg = copy.deepcopy(CFG)
    cfg["mission"]["breach_stop"] = dict(cfg["mission"]["breach_stop"], hold_s=2.0)
    man = kit_manifest(3)
    fleet = FakeFleet(man, cfg, speedup=20.0)
    clock = _SleepClock(fleet.clock(), 20.0)              # deterministic sim time (see above)
    fleet.clock = clock
    for n in fleet.names:
        fleet.drone(n).clock = clock
    monkeypatch.setattr(time, "sleep", clock.sleep)
    names = fleet.names
    agents = {}
    for i, n in enumerate(names):
        d = fleet.drone(n)
        d.set_guided()
        d.arm()
        d.ap.p[2], d.ap.target[2] = 70.0, 70.0          # airborne at 70 m
        d.ap.v = [8.0, 0.0, 0.0]                        # flying east at 8 m/s
        agents[n] = types.SimpleNamespace(gov=SpeedGovernor.from_config(d, fleet.sim_time, cfg), _threads=[],
                                          stop_event=threading.Event())    # T6g: the stop sets it
        agents[n].gov.send(d.ap.p[0] + 1.6, d.ap.p[1], 70.0, velocity=(8.0, 0.0, 0.0))
    # one drone is on the ground: it must be left alone
    ground = names[-1]
    fleet.drone(ground).ap.p[2], fleet.drone(ground).ap.target[2] = 0.19, 0.19
    fleet.drone(ground).ap.v = [0.0, 0.0, 0.0]
    for n in names:                                      # the teleports above are not "history"
        fleet.drone(n).history = []
    sends_before = agents[ground].gov.stats["sends"]
    log = RunLog()
    stopped = brake_and_hold(fleet, agents, names, cfg, log)
    assert set(stopped) == set(names[:-1])
    for n in names[:-1]:
        t = fleet.drone(n).telemetry()
        assert t.speed < cfg["fleet"]["arrive_speed_mps"]
        assert t.mode == "GUIDED" and t.z > 60.0         # holding in the air, NOT landing
        st = agents[n].gov.stats
        assert st["brakes"] > 0
        assert st["max_cmd_h_mps"] <= cfg["mission"]["speed_ceiling_mps"] + 1e-9
        assert st["max_cmd_accel_mps2"] <= cfg["accel_mps2"] + 1e-6
    assert agents[ground].gov.stats["sends"] == sends_before      # never commanded
    kinds = [k for _t, k, _kw in log.events]
    assert kinds == ["breach_brake", "breach_hold"]


def test_run_lands_in_place_only_when_not_a_breach():
    """run.py: a breach stop calls brake_and_hold; the LAND-where-you-are path is kept only
    for the other failures (agent failed, time limit)."""
    import inspect
    import mission.run as run
    src = inspect.getsource(run.main)
    i_brake = src.index("brake_and_hold(")
    i_land = src.index('set_mode("LAND")')
    assert "monitor.should_stop" in src[src.rindex("if not ok", 0, i_brake):i_brake]
    assert src.rindex("elif not ok", 0, i_land) > i_brake


# ---------------------------------------------------------------------------
# 3. Fake-drone model terms (step 7)
# ---------------------------------------------------------------------------
def _fake_drone(cfg, speedup=50.0):
    from mission.tools.t5_dry_run import FakeFleet
    from mission.tools.t6a_dry_run import kit_manifest
    fleet = FakeFleet(kit_manifest(1), cfg, speedup)
    d = fleet.drone(fleet.names[0])
    d.set_guided()
    d.arm()
    return fleet, d


def test_fake_command_delay_holds_a_target_back():
    cfg = copy.deepcopy(CFG)
    cfg["fake_drone"] = dict(cfg["fake_drone"], command_delay_s=0.5)
    fleet, d = _fake_drone(cfg, speedup=5.0)
    x0 = d.telemetry().x
    d.send_target(x0 + 20.0, d.telemetry().y, 0.19, 0.0)
    assert d.ap.target[0] != x0 + 20.0                  # not yet in effect
    time.sleep(0.6 / 5.0 * 1.5)
    d.telemetry()
    assert d.ap.target[0] == x0 + 20.0                  # in effect after the delay


def test_fake_telemetry_delay_shows_an_older_state():
    cfg = copy.deepcopy(CFG)
    cfg["fake_drone"] = dict(cfg["fake_drone"], telemetry_delay_s=0.3)
    fleet, d = _fake_drone(cfg, speedup=5.0)
    d.ap.v = [5.0, 0.0, 0.0]
    d.ap.p[2] = d.ap.target[2] = 70.0
    d.send_target(d.ap.p[0] + 100.0, d.ap.p[1], 70.0, 0.0, velocity=(5.0, 0.0, 0.0))
    time.sleep(1.0 / 5.0)                               # 1 sim s
    t = d.telemetry()
    assert d.ap.p[0] - t.x > 1.0                        # telemetry lags the true position
