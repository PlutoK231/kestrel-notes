"""
T6a tests (no simulator): launch order and pad groups, the separation hold, the speed-loop
rule, the mission time limit, and the radio's tick catch-up. Run: python3 -m pytest mission/tests
"""

import ast
import math
import os

import pytest

from mission.mission_plan import group_pads, plan_mission_t6, spine_arc, spine_point, spine_points
from mission.run import radio_ticks
from mission.safety import separation_conflict
from mission.tests.t6_config import load_t6_config
from mission.settings import REPO_ROOT, load_config, load_params
from mission.speed_loop import next_cruise
from mission.tools.t6a_dry_run import kit_manifest

CFG = load_t6_config()   # T7r2: the T6-era values (mission/tests/t6_config.py)
PARAMS = load_params(CFG["params_file"])
M = CFG["mission"]


@pytest.fixture(scope="module")
def plan():
    return plan_mission_t6(CFG, PARAMS, kit_manifest(12))


def test_full_size_plan_is_9_surveyors_and_3_relays(plan):
    assert (plan.info["surveyors"], plan.info["relays"]) == (9, 3)


def test_launch_order_relays_nearest_first_then_surveyors_west_to_east(plan):
    roles = [plan.roles[n] for n in plan.launch_order]
    assert roles == [("relay", k) for k in range(3)] + [("surveyor", i) for i in range(9)]
    flat = [n for g in plan.launch_groups for n in g]
    assert flat == plan.launch_order                       # groups follow the launch order
    rest = [plan.rest_point(n)[0] for n in plan.launch_order]
    assert rest == sorted(rest)                            # nearest the GCS first, then west->east


def test_launch_groups_pads_far_enough_apart(plan):
    for g in plan.launch_groups:
        assert len(g) <= M["launch_group_max"]
        for i in range(len(g)):
            for j in range(i + 1, len(g)):
                assert math.dist(plan.pads[g[i]], plan.pads[g[j]]) >= M["parallel_pad_sep_m"] - 1e-9
        if len(g) == 2:                                    # one per corridor
            assert {plan.corridor_y[n] for n in g} == {M["launch_corridor_y_m"], -M["launch_corridor_y_m"]}
    assert sum(len(g) == 2 for g in plan.launch_groups) == 4   # kit pads: 4 pairs + 4 singles


def test_group_pads_every_pad_once_and_greedy_pairs():
    pads = {"a": (0, -15), "b": (0, -9), "c": (0, 9), "d": (0, 15), "e": (0, 0)}
    groups = group_pads(pads, 24, 2)
    assert sorted(n for g in groups for n in g) == sorted(pads)
    assert ["a", "c"] in groups and ["b", "d"] in groups and ["e"] in groups


def test_every_planned_sortie_within_the_cap(plan):
    cap = M["plan_fraction"] * PARAMS["T_MAX_BATTERY"] * 60
    sorties = plan.info["expected"]["sortie_s"]
    assert len(sorties) == 12 and max(sorties.values()) <= cap - M["end_margin_s"] + 1e-6
    assert plan.sweep_end_after_first_takeoff_s > plan.info["expected"]["start_t"]   # some sweep


def test_time_limit_follows_the_battery():
    short = dict(PARAMS, T_MAX_BATTERY=15)
    a = plan_mission_t6(CFG, PARAMS, kit_manifest(12)).sweep_end_after_first_takeoff_s
    b = plan_mission_t6(CFG, short, kit_manifest(12)).sweep_end_after_first_takeoff_s
    assert b == pytest.approx(a - 5 * 60 * M["plan_fraction"], abs=1.0)


def test_small_profile_picks_at_most_3():
    cfg = dict(CFG, mission=dict(M, **CFG["t6a_small"]))
    p = plan_mission_t6(cfg, PARAMS, kit_manifest(3), cfg["mission"]["extent_override"])
    assert p.info["flying"] <= 3


def test_queue_points_on_spine_and_spaced(plan):
    sp = plan.spine(plan.y_turn)
    pts = [spine_point(sp, plan.queue_arc(j)) for j in range(12)]
    for a, b in zip(pts, pts[1:]):
        assert math.dist(a, b) >= PARAMS["R_SAFE"] + M["hold_extra_m"] - 1e-6
    assert spine_arc(sp, pts[3]) == pytest.approx(plan.queue_arc(3))


# ----- separation hold --------------------------------------------------------------------
def apron(x, y, z):
    return -366 <= x <= -346 and -25 <= y <= 25 and z < 20


def check(target, others):
    return separation_conflict(target, others, 20.0, 3.0, 5.5, 2.0, apron)


def test_hold_when_a_known_airborne_drone_is_too_close():
    assert check((0, 0, 20), {"B": (22, 0, 20)})[0] == "B"          # 22 < 23 outside the apron
    assert check((0, 0, 20), {"B": (24, 0, 20)}) is None


def test_apron_limits_d25():
    assert check((-356, -15, 5), {"P": (-356, -9, 0.2)}) is None    # parked 6 m away: >= 5.5
    assert check((-356, -15, 1), {"P": (-356, -10, 0.2)})[0] == "P"  # 5.1 m: too close
    assert check((-356, -15, 10), {"A": (-356, 6, 10)}) is None      # airborne pair 21 m >= R_SAFE
    assert check((-356, -15, 10), {"A": (-356, 3, 10)})[0] == "A"


def test_hold_uses_only_the_table_positions():
    """The flight agents get other drones' positions only from their neighbour table: the
    module never touches fleet.py positions."""
    src = open(os.path.join(REPO_ROOT, "mission", "agents", "flight.py")).read()
    tree = ast.parse(src)
    calls = {n.func.attr for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)}
    assert "positions_for_radio" not in calls
    assert "self.table" in src


# ----- speed loop -------------------------------------------------------------------------
def test_speed_loop_up_down_ceiling_floor():
    # T6a's rule with T6a's numbers (ceiling 9.0, no catch-up allowance). T6d (D29) moved
    # the config to ceiling 8.8 with catchup 0.1; that cap is tested in test_t6d.py.
    M = dict(CFG["mission"], speed_ceiling_mps=9.0, catchup_mps=0.0)
    assert next_cruise(8.5, 9.0, M) == 8.6               # peak under 9.4: +0.1
    assert next_cruise(8.9, 9.6, M) == 8.6               # over 9.5: -0.3 at once
    assert next_cruise(8.7, 9.45, M) == 8.7              # in between: keep
    assert next_cruise(9.0, 9.0, M) == 9.0               # never above the ceiling
    assert next_cruise(8.5, 9.9, M) == 8.5               # never below the floor


# ----- radio ticks ------------------------------------------------------------------------
def test_radio_steps_through_every_missed_tick():
    ticks, nxt = radio_ticks(10.0, 10.17, 0.05)
    assert ticks == pytest.approx([10.0, 10.05, 10.10, 10.15]) and nxt == pytest.approx(10.2)
    ticks, nxt = radio_ticks(10.0, 15.0, 0.05)           # a stall: restart, no burst
    assert ticks == [15.0]


def test_line_schedule_speed_changes_only_at_turn_points():
    from mission.sweep import LineSchedule
    s = LineSchedule(0.0, 40.0, 6, 8.5, 2.5, 1.0)
    before = list(s.starts)
    s.set_speed(3, 9.0)
    assert s.starts[:4] == pytest.approx(before[:4])          # earlier segments unchanged
    assert s.speed_of(2) == 8.5 and s.speed_of(5) == 9.0       # later ones keep the new speed
    for t0 in s.starts[1:]:
        _x, y, vx, vy, *_ = s.ref(t0)
        assert abs(abs(y) - 40.0) < 1e-6 and math.hypot(vx, vy) < 1e-9
    peak = max(math.hypot(*s.ref(t)[2:4]) for t in [i * 0.05 for i in range(int(s.duration / 0.05))])
    assert peak <= 9.0 + 1e-9


def test_moving_away_or_staying_is_never_held():
    others = {"B": (22, 0, 20)}
    assert separation_conflict((-1, 0, 20), others, 20.0, 3.0, 5.5, 2.0, apron, current=(0, 0, 20)) is None
    assert separation_conflict((0, 0, 20), others, 20.0, 3.0, 5.5, 2.0, apron, current=(0, 0, 20)) is None
    assert separation_conflict((1, 0, 20), others, 20.0, 3.0, 5.5, 2.0, apron, current=(0, 0, 20))[0] == "B"


def test_gcs_saves_both_report_images(tmp_path, plan):
    from types import SimpleNamespace
    from mission.agents.ground import MissionGcs

    saved, pois = {}, []
    log = SimpleNamespace(event=lambda *a, **k: None, save_image=lambda n, d: saved.__setitem__(n, d),
                          poi=lambda now, **f: pois.append(f))
    stack = SimpleNamespace()
    g = MissionGcs(stack, plan, CFG, lambda: 100.0, log, PARAMS)
    msg = SimpleNamespace(msg_id="m1", payload={"id": 7, "x": 1.0, "y": 2.0, "detect_t": 99.0, "drone": "S3",
                                                "crop": b"\xff\xd8crop", "frame": b"\xff\xd8frame"})
    g.receive_report(msg, 100.0)
    assert set(saved) == {"report_7_crop.jpg", "report_7_frame.jpg"}
    assert pois[0]["image_file"] == "report_7_crop.jpg;report_7_frame.jpg" and pois[0]["latency_s"] == 1.0
    assert g.poi_rows[0]["images"] == ["report_7_crop.jpg", "report_7_frame.jpg"]


def test_t6p_long_pass_route_is_the_full_size_line():
    """T6p: the test tool flies the mission's own schedule at the westmost full-size slot."""
    from mission.tools.t6p_long_pass import schedule
    s = schedule(CFG, PARAMS, kit_manifest(1), 8.8, 6)
    assert s.x == pytest.approx(-221.35, abs=0.01) and s.y_turn == pytest.approx(229.14, abs=0.01)
    assert len(s.starts) == 7                              # half pass + 6 full passes
    peak = max(math.hypot(*s.ref(t)[2:4]) for t in [i * 0.05 for i in range(int(s.duration / 0.05))])
    assert peak == pytest.approx(8.8, abs=1e-6)
