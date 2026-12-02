"""
T4c tests: every horizontal leg the flight library plans stays at or below the
cruise speed in mission.yaml (D18/D19), and a plain go-to refuses long sideways
moves. No simulator needed. Run inside the container:  python3 -m pytest mission/tests
"""

import math

import pytest

from mission.fleet import Drone, Motion, VehicleInfo, leg_route
from mission.planner import plan_lanes
from mission.safety import Geofence, fence_from_config
from mission.settings import load_config
from mission.sweep import Route, lawnmower

CFG = load_config()
MOTION = Motion.from_config(CFG)


def peak_speed(route, dt=0.01):
    t, peak = 0.0, 0.0
    while t <= route.duration + 1.0:
        _x, _y, vx, vy, *_ = route.ref(t)
        peak = max(peak, math.hypot(vx, vy))
        t += dt
    return peak


def test_cruise_is_below_the_hard_limit():
    assert MOTION.speed_mps < CFG["speed_limit_mps"] <= 10.0


@pytest.mark.parametrize("start,end", [
    ((-356, -15), (-221.35, -229.14)),    # pad -> start of lane 0 (T4 out leg)
    ((0, 229.14), (-356, -15)),           # far side -> home
    ((-221.35, 229.14), (-166.01, 229.14)),   # one lane change
    ((0, 0), (5, 0)),                     # a short hop that never reaches cruise
    ((10, 10), (10, 10)),                 # zero length
])
def test_every_library_leg_respects_the_cruise_speed(start, end):
    route = leg_route(start, end, MOTION)
    assert peak_speed(route) <= MOTION.speed_mps + 1e-9
    assert route.ref(route.duration + 1)[:2] == pytest.approx(end)
    assert route.ref(route.duration + 1)[2:6] == pytest.approx((0, 0, 0, 0))   # ends at rest


def test_the_sweep_route_respects_the_cruise_speed():
    p = plan_lanes((-250, 250, -250, 250), 20, CFG["camera_hfov_rad"], 640, 480, 2.5, 5, 0.8, 100, 20, 3)
    route = Route(lawnmower(p.xs, p.y_turn, 6), MOTION.speed_mps, MOTION.accel_mps2, MOTION.smoothing_s)
    assert peak_speed(route, dt=0.05) <= MOTION.speed_mps + 1e-9


def test_goto_refuses_long_sideways_moves():
    info = VehicleInfo("d0", 1, "tcp:127.0.0.1:1", (0.0, 0.0, 0.2), 0.0, None)
    d = Drone(info, CFG["fleet"], fence_from_config(CFG), MOTION)
    # No position yet: refused (never fly blind).
    assert not d.goto(10, 0, 20, 0)
    d._t.x, d._t.y, d._t.z = 0.0, 0.0, 20.0
    r = d.goto(50, 0, 20, 0)
    assert not r and "use fly_to" in r.reason
