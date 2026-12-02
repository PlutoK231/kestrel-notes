"""
Tests for task T6c (D28): speed governor, continuous return path, velocity-based following,
braking-distance hold with hysteresis and minimum time, harness monitor modes, the fake
autopilot, and speed_check on mission run folders. No simulator needed.
"""

import ast
import csv
import glob
import math
import os
import types

import pytest

from mission.agents.flight import MissionDrone
from mission.fleet import SpeedGovernor, Telemetry, leg_route, Motion, Result
from mission.mission_plan import spine_points, spine_route_points, spine_arc
from mission.path import Path, PathFlight, follow_speed_cap
from mission.safety import Geofence, braking_conflict, fence_from_config
from mission.tests.t6_config import load_t6_config
from mission.settings import REPO_ROOT, load_config
from mission.tools.fake_autopilot import FakeAutopilot

CFG = load_t6_config()   # T7r2: the T6-era values (mission/tests/t6_config.py)
R_SAFE = 20.0


# ---------------------------------------------------------------------------
# A drone stand-in: a fake autopilot on a hand-stepped clock.
# ---------------------------------------------------------------------------
class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class SimDrone:
    """Records every target and flies FakeAutopilot when the test steps time."""

    def __init__(self, clock, xyz=(0.0, 0.0, 20.0)):
        self.clock = clock
        self.ap = FakeAutopilot(list(xyz), CFG["fake_drone"])
        self.sent = []

    def telemetry(self):
        (x, y, z), (vx, vy, vz) = self.ap.p, self.ap.v
        return Telemetry(x=x, y=y, z=z, vx=vx, vy=vy, vz=vz)

    def send_target(self, x, y, z, heading_deg, velocity=None, acceleration=None):
        self.sent.append((self.clock(), (x, y, z), velocity, acceleration))
        self.ap.set_target([x, y, z], velocity, acceleration)
        return Result(True, "sent")

    def run(self, dt):
        n = max(1, round(dt / 0.02))
        for _ in range(n):
            self.ap.step(dt / n)
        self.clock.t += dt


def make_gov(clock, drone, ceiling=9.0):
    return SpeedGovernor(drone, clock, ceiling, CFG["accel_mps2"], 3.0, 2.5, 1.0, 1.0)


# ---------------------------------------------------------------------------
# 1. Speed governor (D28 c)
# ---------------------------------------------------------------------------
def test_governor_caps_speed_and_acceleration_of_a_jumping_target():
    """T6b's relay: the requested point jumps 150 m away. The commanded point must move no
    faster than the ceiling and change speed no faster than accel_mps2; the fake drone,
    following it, stays under 9.5 m/s (the autopilot alone chases at 10)."""
    clock = Clock()
    d = SimDrone(clock)
    gov = make_gov(clock, d)
    peak = 0.0
    for k in range(300):                           # 60 s at 5 Hz
        gov.send(150.0 if k < 150 else -50.0, 0.0, 20.0)
        d.run(0.2)
        peak = max(peak, math.hypot(*d.ap.v[:2]))
    speeds = [math.hypot(v[0], v[1]) for _t, _p, v, _a in d.sent]
    assert max(speeds) <= 9.0 + 1e-9
    for (t0, _p0, v0, _a0), (t1, _p1, v1, _a1) in zip(d.sent, d.sent[1:]):
        if t1 > t0:
            assert math.hypot(v1[0] - v0[0], v1[1] - v0[1]) / (t1 - t0) <= CFG["accel_mps2"] + 1e-6
    assert gov.stats["max_cmd_h_mps"] <= 9.0 + 1e-9 and gov.stats["limited"] > 0
    assert peak <= 9.5
    assert abs(d.ap.p[0] - (-50.0)) < 1.0                      # and it does get there


def test_governor_passes_a_feasible_route_almost_unchanged():
    """Our smoothed 8.5 m/s leg already respects the limits: the governed point stays within
    the arrival tolerance (1 m) of the route and the drone arrives."""
    clock = Clock()
    d = SimDrone(clock)
    gov = make_gov(clock, d)
    route = leg_route((0.0, 0.0), (300.0, 0.0), Motion(8.5, 2.5, 1.0, 5.0))
    worst = 0.0
    while clock.t < route.duration + 5:
        x, y, vx, vy, ax, ay, *_ = route.ref(clock.t)
        gov.send(x, y, 20.0, velocity=(vx, vy, 0.0), acceleration=(ax, ay, 0.0))
        worst = max(worst, abs(d.sent[-1][1][0] - x))
        d.run(0.2)
    assert worst < CFG["fleet"]["arrive_tolerance_m"]
    assert abs(d.ap.p[0] - 300.0) < 1.0
    assert gov.stats["max_cmd_h_mps"] <= 8.5 + 0.05


def test_governor_brake_slows_at_accel_and_stops():
    clock = Clock()
    d = SimDrone(clock)
    gov = make_gov(clock, d)
    for _ in range(60):                            # get to 9 m/s eastward
        gov.send(d.ap.p[0] + 100, 0.0, 20.0, velocity=(9.0, 0.0, 0.0))
        d.run(0.2)
    v0 = gov.velocity()[0]
    assert v0 > 8.5
    t0 = clock.t
    while gov.velocity()[0] > 0:
        gov.brake()
        d.run(0.2)
    assert clock.t - t0 >= v0 / CFG["accel_mps2"] - 0.25        # no faster than accel_mps2
    for _ in range(30):
        gov.brake()
        d.run(0.2)
    assert math.hypot(*d.ap.v[:2]) < 0.3


def test_every_agent_send_goes_through_the_governor():
    """No mission agent calls the autopilot's send_target itself: the only caller in the
    agents' code path is SpeedGovernor (mission/fleet.py). Checked on the source."""
    for path in glob.glob(os.path.join(REPO_ROOT, "mission", "agents", "*.py")):
        tree = ast.parse(open(path).read())
        calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
                 and n.func.attr in ("send_target", "goto", "fly_to", "follow_route")]
        bad = [f"{os.path.basename(path)}:{c.lineno} {c.func.attr}" for c in calls
               if not (c.func.attr == "fly_to" and os.path.basename(path) == "drone.py")]
        assert not bad, f"agent code sends targets around the governor: {bad}"
    src = open(os.path.join(REPO_ROOT, "mission", "fleet.py")).read()
    gov = src[src.index("class SpeedGovernor"):src.index("class Result")]
    assert "self.drone.send_target(" in gov


def test_mission_drone_sends_only_through_its_governor():
    """Runtime check: MissionDrone.send_checked and vertical() reach the drone only via gov."""
    clock = Clock()
    d = SimDrone(clock)
    calls = []

    class Gov:
        def send(self, *a, **k):
            calls.append("send")
            return Result(True)

        def brake(self):
            calls.append("brake")
            return Result(True)

    me = types.SimpleNamespace(gov=Gov(), guard=lambda intent: False, step=lambda r: r, drone=d)
    MissionDrone.send_checked(me, 1.0, 2.0, 20.0, velocity=(1.0, 0.0, 0.0))
    me.guard = lambda intent: True
    MissionDrone.send_checked(me, 1.0, 2.0, 20.0, velocity=(1.0, 0.0, 0.0))
    assert calls == ["send", "brake"] and d.sent == []


# ---------------------------------------------------------------------------
# 2. Continuous return path (D28 a)
# ---------------------------------------------------------------------------
def spine_case():
    spine = spine_points((-356.0, 0.0), -221.0, 220.0, 230.0)
    return spine


def test_path_rounds_corners_and_keeps_cruise_speed():
    spine = spine_case()
    start = (-221.0 + 55.0, 230.0)
    s_from = spine_arc(spine, start)
    pts = spine_route_points(spine, s_from, 40.0)
    path = Path([start] + pts[1:], 8.5, 2.0)
    assert len(path.limits) == 1                      # one corner, as an arc
    assert path.limits[0][2] >= 8.5 - 1e-6            # flown at cruise speed
    fl = PathFlight(path, 2.5, 1.0)
    speeds = []
    while not fl.done:
        x, y, vx, vy, ax, ay = fl.step(0.2)
        speeds.append(math.hypot(vx, vy))
        assert math.hypot(ax, ay) <= 2.5 * 1.5        # tangential + corner, bounded
    # No stop on the way: once at cruise, the speed stays up until the final slow-down.
    top = speeds.index(max(speeds))
    end_slow = next(i for i in range(len(speeds) - 1, 0, -1) if speeds[i] > 8.4)
    assert min(speeds[top:end_slow]) > 8.4
    assert max(speeds) <= 8.5 + 1e-6
    ex, ey, *_ = path.at(path.length)
    assert math.dist((ex, ey), pts[-1]) < 1e-6


def test_return_lock_step_keeps_spacing_with_real_autopilot():
    """T6b's failure, re-run on the new path: two drones 55 m apart on the line fly the
    return at the same moment with fake autopilots. Closest approach stays >= R_SAFE + 10."""
    spine = spine_case()
    clocks = Clock()
    drones, flights = [], []
    for k, (start, q) in enumerate([((-221.0, 230.0), 0), ((-166.0, 230.0), 1)]):
        d = SimDrone(clocks, (start[0], start[1], 70.0))
        s_from = spine_arc(spine, start)
        pts = spine_route_points(spine, s_from, 40.0 + 35.0 * q)
        fl = PathFlight(Path([start] + pts[1:], 8.5, 2.0), 2.5, 1.0)
        drones.append(d)
        flights.append((fl, make_gov(clocks, d)))
    closest = math.inf
    for _ in range(600):
        for d, (fl, gov) in zip(drones, flights):
            x, y, vx, vy, ax, ay = fl.step(0.2)
            gov.send(x, y, 70.0, velocity=(vx, vy, 0.0), acceleration=(ax, ay, 0.0))
        for d in drones:
            n = 10
            for _ in range(n):
                d.ap.step(0.02)
        clocks.t += 0.2
        closest = min(closest, math.dist(drones[0].ap.p, drones[1].ap.p))
    assert closest >= R_SAFE + 10


# ---------------------------------------------------------------------------
# 3. Velocity-based following (owner's addition to D28 b)
# ---------------------------------------------------------------------------
def straight():
    return Path([(0.0, 0.0), (1000.0, 0.0)], 9.0, 2.0)


def cap_for(gap, lead_v, me=(0.0, 0.0, 70.0)):
    others = {"lead": (me[0] + gap, 0.0, 70.0, lead_v, 0.0, 0.0)}
    return follow_speed_cap(straight(), 0.0, me, others, R_SAFE, 2.5, 6.0, 1.2, 26.0, 20.0, 2.0)


def test_follow_cap_lower_when_leader_slows():
    assert cap_for(55, 9.0) >= 9.0                    # leader at cruise, 55 m: no slow-down
    assert cap_for(55, 4.0) < cap_for(55, 9.0)        # leader slowing: we slow too
    assert cap_for(55, 0.0) < cap_for(55, 4.0)
    assert cap_for(26, 0.0) == 0.0                    # stopped leader at R_SAFE + margin: stop
    # The rule: braking from the cap (after the reaction time) ends >= R_SAFE + margin behind.
    for gap, v in [(40, 0.0), (55, 3.0), (80, 0.0)]:
        w = cap_for(gap, v)
        assert w * 1.2 + w * w / 5.0 - v * v / 5.0 <= gap - 26.0 + 1e-6


def test_follow_ignores_drones_not_ahead_on_our_path():
    me = (100.0, 0.0, 70.0)
    p = straight()
    base = dict(r_safe=R_SAFE, accel=2.5, margin_m=6.0, reaction_s=1.2, lateral_m=26.0, vertical_m=20.0,
                airborne_above_m=2.0)
    for other in [(60.0, 0.0, 70.0, 0, 0, 0),          # behind us
                  (130.0, 60.0, 70.0, 0, 0, 0),        # off to the side
                  (130.0, 0.0, 45.0, 0, 0, 0),         # another layer (25 m below)
                  (130.0, 0.0, 0.19, 0, 0, 0)]:        # parked
        assert follow_speed_cap(p, 100.0, me, {"o": other}, **base) == math.inf


def test_follower_slows_early_when_leader_brakes():
    """Closed loop with fake autopilots: the leader brakes hard to a stop mid-path; the
    follower (55 m behind, following from the leader's state) slows early and smoothly and
    stops >= R_SAFE + a few metres behind, without a single hold."""
    clock = Clock()
    lead = SimDrone(clock, (55.0, 0.0, 70.0))
    fol = SimDrone(clock, (0.0, 0.0, 70.0))
    fl_l = PathFlight(Path([(55.0, 0.0), (1000.0, 0.0)], 9.0, 2.0), 2.5, 1.0)
    fl_f = PathFlight(Path([(0.0, 0.0), (1000.0, 0.0)], 9.0, 2.0), 2.5, 1.0)
    g_l, g_f = make_gov(clock, lead), make_gov(clock, fol)
    closest, first_slow, lead_brake, lead_stopped = math.inf, None, None, None
    for k in range(400):
        hold = clock.t >= 30.0
        if hold and lead_brake is None:
            lead_brake = clock.t
        x, y, vx, vy, ax, ay = fl_l.step(0.2, hold=hold)          # as fly_path sends it
        g_l.send(x, y, 70.0, velocity=(vx, vy, 0.0), acceleration=(ax, ay, 0.0))
        others = {"lead": tuple(lead.ap.p) + tuple(lead.ap.v)}
        cap = follow_speed_cap(fl_f.path, fl_f.s, tuple(fol.ap.p), others, R_SAFE, 2.5, 6.0, 1.2, 26.0, 20.0, 2.0)
        if cap < 9.0 - 0.05 and first_slow is None:
            first_slow = clock.t
        x, y, vx, vy, ax, ay = fl_f.step(0.2, cap)
        g_f.send(x, y, 70.0, velocity=(vx, vy, 0.0), acceleration=(ax, ay, 0.0))
        for d in (lead, fol):
            for _ in range(10):
                d.ap.step(0.02)
        clock.t += 0.2
        closest = min(closest, math.dist(lead.ap.p, fol.ap.p))
        if lead_brake is not None and lead_stopped is None and math.hypot(*lead.ap.v[:2]) < 0.3:
            lead_stopped = clock.t
        others_f = {"lead": tuple(lead.ap.p) + tuple(lead.ap.v)}
        c = braking_conflict(tuple(fol.ap.p), tuple(fol.ap.v), tuple(fol.ap.v), others_f, R_SAFE, 2.5, 3.0,
                             5.5, 2.0, lambda *_: False)
        assert c is None, f"a hold would have been needed at {clock.t:.1f}: {c}"
    # Early: the follower started slowing while the leader was still moving (not when it had
    # already stopped, as in T6b), and never needed a hold (checked above every step).
    assert first_slow is not None and lead_brake < first_slow < lead_stopped
    assert closest >= R_SAFE + 3.0


# ---------------------------------------------------------------------------
# 3b / 4. Braking-distance hold, hysteresis, minimum hold time
# ---------------------------------------------------------------------------
def no_apron(*_):
    return False


def test_hold_distance_includes_braking():
    me, v = (0.0, 0.0, 70.0), (9.0, 0.0, 0.0)
    stopped_at = lambda d: {"o": (d, 0.0, 70.0, 0.0, 0.0, 0.0)}
    limit = R_SAFE + 9.0 ** 2 / (2 * 2.5) + 3.0                 # 39.2 m
    c = braking_conflict(me, v, v, stopped_at(38.0), R_SAFE, 2.5, 3.0, 5.5, 2.0, no_apron)
    assert c and abs(c[2] - limit) < 1e-6                        # 38 m at 9 m/s: brake
    assert braking_conflict(me, v, v, stopped_at(40.0), R_SAFE, 2.5, 3.0, 5.5, 2.0, no_apron) is None
    still = (0.0, 0.0, 0.0)
    assert braking_conflict(me, still, still, stopped_at(24.0), R_SAFE, 2.5, 3.0, 5.5, 2.0, no_apron) is None
    away = (-9.0, 0.0, 0.0)                                      # moving away: never a hold
    assert braking_conflict(me, away, away, stopped_at(21.0), R_SAFE, 2.5, 3.0, 5.5, 2.0, no_apron) is None
    # Both moving the same way at the same speed: closing 0 -> R_SAFE + margin only.
    same = {"o": (30.0, 0.0, 70.0, 9.0, 0.0, 0.0)}
    assert braking_conflict(me, v, v, same, R_SAFE, 2.5, 3.0, 5.5, 2.0, no_apron) is None
    # A parked drone: 5.5 m, no braking term (landing beside a parked drone, D25).
    parked = {"p": (6.0, 0.0, 0.19, 0.0, 0.0, 0.0)}
    down = (0.0, 0.0, -3.0)
    assert braking_conflict((0.0, 0.0, 3.0), down, down, parked, R_SAFE, 2.5, 3.0, 5.5, 2.0, no_apron) is None


class GuardStub:
    """Just enough of a MissionDrone for MissionDrone.guard()."""

    def __init__(self, clock):
        self.clock = clock
        self.mcfg = dict(hold_hysteresis_m=2.0, hold_margin_m=3.0, parked_min_m=5.5, min_hold_s=0.5)
        self.cfg = {"accel_mps2": 2.5}
        self.fcfg = {"airborne_above_m": 2.0}
        self.params = {"R_SAFE": R_SAFE}
        self.plan = types.SimpleNamespace(in_apron_zone=no_apron)
        self.pos, self.vel, self.other = (0.0, 0.0, 70.0), (0.0, 0.0, 0.0), (30.0, 0.0, 70.0)
        self._hold, self.holds, self.state, self.name = None, 0, "returning", "me"
        self.events = []
        self.log = types.SimpleNamespace(event=lambda t, kind, **k: self.events.append((t, kind)))
        self.drone = types.SimpleNamespace(telemetry=lambda: Telemetry(vx=0.0, vy=0.0, vz=0.0))
        self.extra = {}                # T6h (D34): guard() puts whom we hold for here

    def own_position(self):
        return self.pos

    def own_velocity(self):
        return self.vel

    def others(self, now, with_velocity=False):
        return {"o": self.other + (0.0, 0.0, 0.0)}


def test_hold_hysteresis_and_minimum_time():
    clock = Clock()
    g = GuardStub(clock)
    intent = (1.0, 0.0, 0.0)                         # we want to move toward the other drone
    g.other = (23.0, 0.0, 70.0)                      # 23 m: inside R_SAFE + 3 (+ tiny braking)
    assert MissionDrone.guard(g, intent) is True and g.holds == 1
    g.other = (24.0, 0.0, 70.0)                      # clear of the start limit, not of +2 m
    clock.t = 1.0
    assert MissionDrone.guard(g, intent) is True     # hysteresis: still holding
    g.other = (26.0, 0.0, 70.0)                      # now clear by the same check + 2 m
    clock.t = 1.1
    assert MissionDrone.guard(g, intent) is False
    assert [k for _t, k in g.events] == ["safety_hold", "safety_hold_end"]
    # Minimum hold time: a hold that clears at once still lasts min_hold_s.
    g.other = (22.0, 0.0, 70.0)
    clock.t = 2.0
    assert MissionDrone.guard(g, intent) is True
    g.other = (40.0, 0.0, 70.0)
    clock.t = 2.2
    assert MissionDrone.guard(g, intent) is True     # 0.2 s < min_hold_s
    clock.t = 2.6
    assert MissionDrone.guard(g, intent) is False
    assert g.holds == 2                               # no hold / end / hold loop (T6b: 4,444)


# ---------------------------------------------------------------------------
# 5. Fake autopilot (D28 d)
# ---------------------------------------------------------------------------
def test_fake_autopilot_overshoots_a_little_and_chases_at_its_own_speed():
    route = leg_route((0.0, 0.0), (400.0, 0.0), Motion(9.0, 2.5, 1.0, 5.0))
    for raw in (False, True):
        ap, t, nxt, peak = FakeAutopilot([0.0, 0.0, 20.0], CFG["fake_drone"]), 0.0, 0.0, 0.0
        while t < route.duration + 5:
            if t >= nxt:
                x, y, vx, vy, ax, ay, *_ = route.ref(t)
                ap.set_target([400.0, 0.0, 20.0] if raw else [x, y, 20.0],
                              None if raw else (vx, vy, 0.0), None if raw else (ax, ay, 0.0))
                nxt += 0.2
            ap.step(0.02)
            t += 0.02
            peak = max(peak, math.hypot(*ap.v[:2]))
        if raw:
            assert 9.9 <= peak <= 10.1                # the autopilot's own speed (T4b, T6b)
        else:
            assert 9.25 <= peak <= 9.5                # about 4% over 9.0, like the real one


def test_fake_autopilot_cannot_stop_instantly():
    """Told to "stop here" at 9 m/s, it overshoots the point by at least v^2 / (2 brake_max)
    (T6a's fake drones stopped dead; T6b's real ones needed about 16 m)."""
    ap2 = FakeAutopilot([0.0, 0.0, 70.0], CFG["fake_drone"])
    ap2.v = [9.0, 0.0, 0.0]
    far = 0.0
    for _ in range(500):
        ap2.set_target([0.0, 0.0, 70.0])
        ap2.step(0.02)
        far = max(far, ap2.p[0])
    assert far >= 9.0 ** 2 / (2 * CFG["fake_drone"]["brake_max_mps2"]) - 0.5


# ---------------------------------------------------------------------------
# 6. Harness monitor modes (D28 e)
# ---------------------------------------------------------------------------
def test_monitor_modes():
    from mission.run import HarnessMonitor
    fence = fence_from_config(CFG)
    pos = {"a": (0.0, 0.0, 70.0), "b": (15.0, 0.0, 70.0), "c": (200.0, 0.0, 0.19)}
    t = HarnessMonitor("test", R_SAFE, 5.5, 2.0, fence)
    assert not t.should_stop
    assert t.check(pos, 1.0) and t.should_stop                   # test: stop the run
    e = HarnessMonitor("evaluation", R_SAFE, 5.5, 2.0, fence)
    assert e.check(pos, 1.0) and not e.should_stop               # evaluation: log only
    assert e.breaches[0][:3] == ("separation", "a", "b")
    with pytest.raises(ValueError):
        HarnessMonitor("off", R_SAFE, 5.5, 2.0, fence)
    assert CFG["mission"]["monitor_mode"] in ("test", "evaluation")


# ---------------------------------------------------------------------------
# 7. speed_check reads mission run folders
# ---------------------------------------------------------------------------
def test_speed_check_reads_mission_telemetry(tmp_path):
    import json
    from analysis.speed_check import read_telemetry, summarise
    json.dump({"vehicles": [{"name": "a"}, {"name": "b"}]}, open(tmp_path / "manifest.json", "w"))
    with open(tmp_path / "telemetry.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_common_s", "drone", "x", "y", "z"])
        for k in range(20):
            w.writerow([k * 0.2, "a", 2.0 * k * 0.2, 0, 20])        # 2 m/s
            w.writerow([k * 0.2, "b", 5.0 * k * 0.2, 0, 20])        # 5 m/s
    tracks = read_telemetry(str(tmp_path))
    assert set(tracks) == {"a", "b"}
    s = summarise(tracks, 0.2)
    assert abs(s["b"]["over_0.2s"]["horizontal"]["max_mps"] - 5.0) < 1e-6


# ---------------------------------------------------------------------------
# Regression (found in the T6c dry run): a move ends only when the command is at rest
# ---------------------------------------------------------------------------
def test_climb_ends_only_when_settled():
    """vertical() used to return as soon as the drone was within 0.5 m of the target height,
    while the governor still commanded +1.6 m/s up; the drone then kept climbing to the 80 m
    geofence while waiting. Now it returns only when the drone and the command are at rest,
    and the drone stays at 70 m afterwards even with no more targets sent."""
    import threading
    clock = Clock()
    d = SimDrone(clock, (0.0, 0.0, 20.0))
    d.motion = Motion(8.5, 2.5, 1.0, 5.0)
    me = types.SimpleNamespace(
        drone=d, gov=make_gov(clock, d), clock=clock, poll=lambda: None, guard=lambda intent: False,
        step=lambda r: r, stop_event=threading.Event(), fcfg=CFG["fleet"],
        _sleep_tick=lambda rate: d.run(1.0 / rate))
    me.settled = lambda: MissionDrone.settled(me)
    MissionDrone.vertical(me, 70.0, 2.5)
    assert abs(d.ap.p[2] - 70.0) <= 0.5
    assert max(abs(c) for c in me.gov.velocity()) <= CFG["fleet"]["settled_cmd_mps"]
    for _ in range(100):                             # 20 s with no new target
        d.run(0.2)
    assert abs(d.ap.p[2] - 70.0) <= 0.5


def test_vertical_to_the_height_we_are_at_intends_no_motion():
    """T7r2 node dry run (seed 1): vertical(45) at 45 m sent the hold an intended DESCENT
    (sign -1), so a drone right above another waiting 25 m below held for ever (deadlock).
    At the target height the intent must be zero."""
    import threading
    clock = Clock()
    d = SimDrone(clock, (0.0, 0.0, 45.0))
    d.motion = Motion(8.5, 2.5, 1.0, 5.0)
    intents = []
    me = types.SimpleNamespace(
        drone=d, gov=make_gov(clock, d), clock=clock, poll=lambda: None,
        guard=lambda intent: intents.append(tuple(intent)) or False,
        step=lambda r: r, stop_event=threading.Event(), fcfg=CFG["fleet"],
        _sleep_tick=lambda rate: d.run(1.0 / rate))
    me.settled = lambda: MissionDrone.settled(me)
    MissionDrone.vertical(me, 45.0, 2.5)
    assert intents and all(i == (0.0, 0.0, 0.0) for i in intents)
    intents.clear()
    MissionDrone.vertical(me, 40.0, 2.5)              # a real descent still says so
    assert intents[0][2] < 0


def test_t9_185_a_vertical_move_stops_when_its_abort_says_so():
    """T9-185: a lander's descent with vertical_abort set stops (brakes, returns) as soon as the
    abort is true, and says so in _vertical_aborted; without one it goes on to the end."""
    import threading
    clock = Clock()
    d = SimDrone(clock, (0.0, 0.0, 74.0))
    d.motion = Motion(8.5, 2.5, 1.0, 5.0)
    me = types.SimpleNamespace(
        drone=d, gov=make_gov(clock, d), clock=clock, poll=lambda: None, guard=lambda intent: False,
        step=lambda r: r, stop_event=threading.Event(), fcfg=CFG["fleet"],
        _sleep_tick=lambda rate: d.run(1.0 / rate), _vertical_aborted=False)
    me.settled = lambda: MissionDrone.settled(me)
    me.vertical_abort = lambda: d.ap.p[2] < 60.0          # (a spare starts out beside our pad)
    MissionDrone.vertical(me, 20.0, 2.5)
    assert me._vertical_aborted and 50.0 < d.ap.p[2] < 61.0
    me.vertical_abort, me._vertical_aborted = None, False
    MissionDrone.vertical(me, 20.0, 2.5)
    assert not me._vertical_aborted and abs(d.ap.p[2] - 20.0) <= 0.5


def test_t9_185_config_and_the_departing_rule():
    """The T9-45 departing rule, now its own check (_departing_near), used by the descent abort."""
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    from mission.settings import load_config
    assert float(load_config()["swaps"]["descent_abort_min_z_m"]) == 30.0
    s = SwapDrone.__new__(SwapDrone)
    s.name, s.lost, s.clock = "me", set(), (lambda: 100.0)
    s.sc = SimpleNamespace(depart_block_m=25.0, column_limit_extra_m=3.5, r_safe=21.0, runtime_buffer_m=1.0)
    E = lambda st, x, y, z: SimpleNamespace(state=st, x=x, y=y, z=z, recv_t=99.5, extra={})
    heard = {"12": E("job_out", -364.0, 12.0, 47.0)}
    s.table = SimpleNamespace(names=lambda: list(heard), get=heard.get)
    assert s._departing_near((-356.0, -9.0)) == "12"              # 22.5 m < 23.5 m
    heard["12"] = E("job_out", -368.0, 15.0, 47.0)                  # 26.8 m: not near
    assert s._departing_near((-356.0, -9.0)) is None
    heard["12"] = E("riding_out", -364.0, 12.0, 47.0)               # no longer departing
    assert s._departing_near((-356.0, -9.0)) is None
