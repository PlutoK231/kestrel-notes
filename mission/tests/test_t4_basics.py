"""
Unit tests for T4: planner (SPEC 4.1-4.3), sweep profile, pixel-to-ground and
the confirmation rule. No simulator needed.
Run inside the container, from /workspace:   python3 -m pytest mission/tests
"""

import math

import pytest

from mission.detect import Confirmer, pixel_to_ground
from mission.planner import PlanError, focal_px, footprint, pass_time, plan_lanes
from mission.settings import load_config
from mission.sweep import Route, lane_order, lawnmower, trapezoid, y_ref

CFG = load_config()
P = CFG["planner"]
HFOV = CFG["camera_hfov_rad"]
EXTENT = (-250, 250, -250, 250)       # manifest roi.mission_extent_enu


def plan(alt, r_comm=100, r_safe=20, hop_margin=None):
    """hop_margin: None = mission.yaml's (0.95 since T7r2, D46). The two spacing tests below
    were written for 0.8 and now name it explicitly (same formula, same numbers)."""
    return plan_lanes(EXTENT, alt, HFOV, 640, 480, P["edge_see_m"], P["strip_overlap_m"],
                      P["hop_margin"] if hop_margin is None else hop_margin, r_comm, r_safe,
                      P["safety_extra_m"])


# ----- planner: SPEC section 4 numbers ------------------------------------------
def test_footprint_at_20m():
    w, lf = footprint(20, HFOV, 640, 480)
    assert w == pytest.approx(62.3, abs=0.05)
    assert lf == pytest.approx(46.7, abs=0.05)


def test_focal_length():
    assert focal_px(HFOV, 640) == pytest.approx(205.5, abs=0.05)


def test_lanes_at_20m():
    p = plan(20)
    assert len(p.xs) == 9
    assert p.spacing == pytest.approx(55.3, abs=0.05)
    assert p.xs[0] == pytest.approx(-221.4, abs=0.05)
    assert p.xs[-1] == pytest.approx(221.4, abs=0.05)
    assert p.y_turn == pytest.approx(229.1, abs=0.05)


def test_lanes_at_25m():
    assert len(plan(25).xs) == 7


def test_lanes_cover_the_whole_width():
    for alt in (15, 20, 25, 30):
        p = plan(alt)
        assert p.xs[0] - p.width / 2 <= EXTENT[0] - P["edge_see_m"] + 1e-6
        assert p.xs[-1] + p.width / 2 >= EXTENT[1] + P["edge_see_m"] - 1e-6
        assert p.spacing <= p.width - P["strip_overlap_m"] + 1e-6     # strips overlap


def test_small_r_comm_limits_spacing():
    p = plan(20, r_comm=50, hop_margin=0.8)   # 0.8 * 50 = 40 m < 57.3 m
    assert p.spacing <= 40 + 1e-6
    p = plan(20, r_comm=50)               # T7r2 (D46): 0.95 * 50 = 47.5 m < 57.3 m
    assert p.spacing <= 47.5 + 1e-6 and p.spacing > 40


def test_planner_refuses_unsafe_spacing():
    with pytest.raises(PlanError):
        plan(20, r_comm=25, hop_margin=0.8)   # spacing 20 m < R_SAFE + 3
    with pytest.raises(PlanError):
        plan(20, r_comm=24)               # T7r2: 0.95 * 24 = 22.8 m < R_SAFE + 3


def test_pass_time():
    assert pass_time(229.1, 10, 2.5) == pytest.approx(49.8, abs=0.05)


# ----- sweep profile: never faster than 10 m/s or harsher than 2.5 m/s^2 ----------
def check_limits(fn, t_end, v=10, a=2.5, dt=0.01):
    prev_pos, prev_vel = None, None
    t = 0.0
    while t <= t_end:
        pos, vel = fn(t)
        assert abs(vel) <= v + 1e-9
        if prev_pos is not None:
            assert abs(pos - prev_pos) / dt <= v + 1e-6
            assert abs(vel - prev_vel) / dt <= a + 1e-6
        prev_pos, prev_vel = pos, vel
        t += dt


def test_trapezoid_limits_and_ends():
    check_limits(lambda t: trapezoid(458.2, 10, 2.5, t), 60)
    assert trapezoid(458.2, 10, 2.5, 0) == (0.0, 0.0)
    assert trapezoid(458.2, 10, 2.5, 100) == (458.2, 0.0)
    check_limits(lambda t: trapezoid(15, 10, 2.5, t), 10)     # short move: a triangle


def test_y_ref_limits_and_turns():
    check_limits(lambda t: y_ref(t, 229.1, 10, 2.5), 400)
    assert y_ref(0, 229.1, 10, 2.5) == (0.0, 0.0)
    ys = [y_ref(t / 10, 229.1, 10, 2.5)[0] for t in range(4000)]
    assert max(ys) == pytest.approx(229.1, abs=0.01)
    assert min(ys) == pytest.approx(-229.1, abs=0.01)


def test_route_limits():
    xs = plan(20).xs
    route = Route(lawnmower(xs, 229.1, 12), 10, 2.5)
    dt, t = 0.01, 0.0
    prev = route.ref(0)
    while t < route.duration:
        t += dt
        cur = route.ref(t)
        speed = math.hypot(cur[2], cur[3])
        assert speed <= 10 + 1e-9
        acc = math.hypot(cur[2] - prev[2], cur[3] - prev[3]) / dt
        assert acc <= 2.5 + 1e-6
        prev = cur
    end = route.ref(route.duration + 1)
    assert end[2] == 0 and end[3] == 0


def test_route_acceleration_matches_velocity_change():
    route = Route(lawnmower(plan(20).xs, 229.1, 4), 10, 2.5)
    dt = 0.001
    for k in range(1, 2000):
        t = k * 0.1 + 0.0005
        a, b = route.ref(t), route.ref(t + dt)
        if a[6] != b[6]:
            continue                               # skip segment boundaries
        assert (b[2] - a[2]) / dt == pytest.approx(a[4], abs=1e-3)
        assert (b[3] - a[3]) / dt == pytest.approx(a[5], abs=1e-3)


def test_lawnmower_order():
    assert lane_order(3, 7) == [0, 1, 2, 1, 0, 1, 2]
    segs = lawnmower([0, 50, 100], 200, 3)
    assert [(s.kind, s.lane) for s in segs] == [("pass", 0), ("shift", 1), ("pass", 1),
                                                ("shift", 2), ("pass", 2)]
    assert segs[0].start == (0, -200) and segs[0].end == (0, 200)     # lane 0 northbound
    assert segs[2].start == (50, 200) and segs[2].end == (50, -200)   # lane 1 southbound
    for a, b in zip(segs, segs[1:]):
        assert a.end == b.start                                       # no jumps


# ----- pixel to ground ----------------------------------------------------------
FX = focal_px(HFOV, 640)


def test_centre_pixel_is_below_the_drone():
    assert pixel_to_ground(320, 240, 640, 480, FX, -100, 50, 20, 0) == pytest.approx((-100, 50))


def test_pixel_offsets_facing_north():
    # 100 px right of centre at 20 m: 100 * 20 / 205.5 = 9.73 m east.
    x, y = pixel_to_ground(420, 240, 640, 480, FX, 0, 0, 20, 0)
    assert (x, y) == pytest.approx((100 * 20 / FX, 0))
    # 100 px above centre: 9.73 m north.
    x, y = pixel_to_ground(320, 140, 640, 480, FX, 0, 0, 20, 0)
    assert (x, y) == pytest.approx((0, 100 * 20 / FX))


def test_pixel_offsets_facing_east():
    # Facing east, the top of the image points east and the right points south.
    x, y = pixel_to_ground(320, 140, 640, 480, FX, 0, 0, 20, 90)
    assert (x, y) == pytest.approx((100 * 20 / FX, 0))
    x, y = pixel_to_ground(420, 240, 640, 480, FX, 0, 0, 20, 90)
    assert (x, y) == pytest.approx((0, -100 * 20 / FX))


def test_image_corner_is_at_the_footprint_corner():
    w, lf = footprint(20, HFOV, 640, 480)
    assert pixel_to_ground(640, 0, 640, 480, FX, 0, 0, 20, 0) == pytest.approx((w / 2, lf / 2))


# ----- confirmation rule ---------------------------------------------------------
def test_three_frames_within_one_second_confirm():
    c = Confirmer(3, 1.0, 2.0)
    assert c.add(5, 10.0, 1, 1) is None
    assert c.add(5, 10.1, 1, 1) is None
    s = c.add(5, 10.2, 1, 1)
    assert s is not None and s.marker_id == 5
    assert len(c.confirming_frames(s)) == 3
    assert c.add(5, 10.3, 1, 1) is None           # confirmed only once per sighting


def test_frames_spread_over_more_than_one_second_do_not_confirm():
    c = Confirmer(3, 1.0, 2.0)
    assert c.add(5, 10.0, 1, 1) is None
    assert c.add(5, 10.6, 1, 1) is None
    assert c.add(5, 11.2, 1, 1) is None           # 10.0 is now 1.2 s old: only 2 in the window
    assert c.add(5, 11.5, 1, 1) is not None       # 10.6, 11.2, 11.5 are within 1 s


def test_ids_are_confirmed_separately():
    c = Confirmer(3, 1.0, 2.0)
    c.add(1, 0.0, 0, 0)
    c.add(2, 0.1, 0, 0)
    c.add(1, 0.2, 0, 0)
    assert c.add(2, 0.3, 0, 0) is None             # id 2 has only 2 frames
    assert c.add(1, 0.4, 0, 0) is not None


def test_a_new_sighting_after_a_gap():
    c = Confirmer(3, 1.0, 2.0)
    for t in (0.0, 0.1, 0.2):
        c.add(7, t, 0, 0)
    c.tick(5.0)                                    # unseen for 4.8 s: the sighting closes
    closed = c.pop_closed()
    assert len(closed) == 1 and closed[0].confirmed_at == 2
    for t in (5.0, 5.1):
        assert c.add(7, t, 0, 0) is None
    assert c.add(7, 5.2, 0, 0) is not None         # a second fly-over confirms again


def test_smoothed_route_limits_and_continuity():
    xs = plan(20).xs
    route = Route(lawnmower(xs, 229.1, 4), 10, 2.5, smooth_s=0.5)
    dt, t = 0.01, 0.0
    prev = route.ref(0)
    assert prev[:6] == pytest.approx((xs[0], -229.1, 0, 0, 0, 0))
    while t < route.duration:
        t += dt
        cur = route.ref(t)
        assert math.hypot(cur[2], cur[3]) <= 10 + 1e-9            # speed
        assert math.hypot(cur[4], cur[5]) <= 2.5 + 1e-9            # acceleration
        # jerk limited: acceleration changes by at most 2.5 / 0.5 = 5 m/s^3
        # (except where a segment turns a corner, where the drone is at rest)
        if cur[6] == prev[6]:
            assert math.hypot(cur[4] - prev[4], cur[5] - prev[5]) / dt <= 5 + 1e-6
        # no position jumps
        assert math.dist(cur[:2], prev[:2]) <= 10 * dt + 1e-3
        prev = cur
    assert route.ref(route.duration)[:2] == pytest.approx(route.segments[-1].end)
