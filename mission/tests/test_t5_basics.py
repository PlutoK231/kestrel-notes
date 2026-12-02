"""
T5 tests (no simulator): relay planning, the shared line route, the stop point after
RECALL, and the D21 neighbour table. Run:  python3 -m pytest mission/tests
"""

import math

import pytest

from mission.agents.base import NeighbourTable
from mission.planner import chain_hops, relay_count, relay_points
from mission.settings import load_config
from mission.sweep import line_route

CFG = load_config()
GCS = (-365.0, 0.0, 2.0)
V, A, TAU = CFG["speed_mps"], CFG["accel_mps2"], CFG["fleet"]["route_smoothing_s"]


def test_relay_points_are_evenly_spaced_on_the_gcs_line():
    pts = relay_points(GCS, (-221.4, 60.0), 2, 20)
    assert pts[0][:2] == pytest.approx((-365 + 143.6 / 3, 20.0))
    assert pts[1][:2] == pytest.approx((-365 + 2 * 143.6 / 3, 40.0))
    assert all(p[2] == 20 for p in pts)


def test_task_formation_hops_and_planner_choice():
    # Task T5: 2 relays at +-60 m give hops of about 52 m; the planner itself picks 1
    # (longest hop 79.9 m, just inside 0.8 x 100 m).
    hops = chain_hops(GCS, -221.35, 60.0, 2, 20)
    assert max(hops) < 56
    assert relay_count(GCS, -221.35, 60.0, 20, 0.8, 100) == 1
    assert relay_count(GCS, -221.35, 60.0, 20, 0.8, 50) > 1


def test_line_route_never_exceeds_cruise_and_starts_at_rest_on_y0():
    r = line_route(-221.35, 40.0, 6, V, A, TAU)
    x, y, vx, vy, *_ = r.ref(0.0)
    assert (x, y, vx, vy) == pytest.approx((-221.35, 0.0, 0.0, 0.0))
    t, peak = 0.0, 0.0
    while t < r.duration:
        _x, y, vx, vy, *_ = r.ref(t)
        peak = max(peak, math.hypot(vx, vy))
        assert abs(y) <= 40.0 + 1e-6
        t += 0.02
    assert peak <= V + 1e-9


def test_every_segment_boundary_is_at_rest_at_a_turn_point():
    r = line_route(0.0, 40.0, 4, V, A, TAU)
    for s in r.starts[1:]:
        _x, y, vx, vy, *_ = r.ref(s)
        assert abs(abs(y) - 40.0) < 1e-6 and math.hypot(vx, vy) < 1e-9


def test_neighbour_table_dead_reckons_and_goes_stale():
    tab = NeighbourTable(stale_after_s=1.0)
    hb = {"pos": (0.0, 0.0, 20.0), "vel": (0.0, 8.5, 0.0), "clock": 100.0, "role": "surveyor",
          "slot": 0, "state": "sweeping", "seq": 5}
    tab.update("S0", hb, 100.05)
    x, y, z, *_, age, stale = tab.estimate("S0", 100.4)
    assert (x, y, z) == pytest.approx((0.0, 8.5 * 0.4, 20.0)) and age == pytest.approx(0.4) and not stale
    assert tab.estimate("S0", 101.2)[-1] is True               # older than 1 s: stale
    tab.update("S0", dict(hb, seq=4, pos=(9, 9, 9)), 100.5)     # an older heartbeat arriving late
    assert tab.get("S0").x == 0.0                               # ... is ignored
    assert tab.estimate("nobody", 100.0) is None
