"""
T7r2 planner tests (D49, D50, D51, task 2.4-2.6): the 13 + 1 fleet, launch and landing pairs,
in-fence routes, the sortie timeline (sortie 2 planned backwards), refusing a bad plan.
"""

import copy
import math

import pytest

from mission.mission_plan import home_route, out_route, plan_mission, working_point

from mission.planner import PlanError
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import kit_manifest

CFG = load_config()
PARAMS = load_params(CFG["params_file"])
M = CFG["mission"]


@pytest.fixture(scope="module")
def plan():
    return plan_mission(CFG, PARAMS, kit_manifest(14), t_start=100.0)


def test_fleet_is_9_surveyors_4_relays_1_spare(plan):
    assert (plan.info["surveyors"], plan.info["relays"], len(plan.spares)) == (9, 4, 1)
    sp = plan.spares[0]
    assert plan.spawn_pads[sp][1] in (-3.0, 3.0)              # a column 3/4 pad


def test_launch_order_d22_and_sortie1_groups_paired(plan):
    roles = [plan.roles[n] for n in plan.launch_order]
    assert roles == [("relay", k) for k in range(4)] + [("surveyor", i) for i in range(9)]
    for g in plan.launch_groups:
        for i in range(len(g)):
            for j in range(i + 1, len(g)):
                assert math.dist(plan.spawn_pads[g[i]], plan.spawn_pads[g[j]]) >= 24 - 1e-9


def test_home_pads_d51(plan):
    home = {n: plan.home_pads[n] for n in plan.roles}
    assert len(set(home.values())) == 13
    assert all(p[1] in (-15.0, -9.0, 9.0, 15.0) for p in home.values())      # columns 1, 2, 5, 6
    order = plan.trickle_order
    for a, b in zip(order, order[1:]):
        assert math.dist(home[a], home[b]) >= 24
    for g in plan.sorties["groups"][2]:
        assert len(g) <= 2
        if len(g) == 2:
            assert math.dist(home[g[0]], home[g[1]]) >= 24
    assert order[-4:] == [plan.name_of("relay", k) for k in (3, 2, 1, 0)]          # relays last


def test_every_route_inside_the_fence_margin(plan):
    assert plan.info["route_problems"] == []
    fence = plan.fence
    for n in plan.roles:
        for y in (-plan.y_turn, -100.0, 0.0, 57.0, plan.y_turn):
            wp = working_point(plan, n, y)
            assert fence.route_inside([wp] + home_route(plan, n, wp, y, plan.home_pads[n]))
        pts = out_route(plan, n, plan.spawn_pads[n], working_point(plan, n, 0.0))
        assert all(p[2] <= plan.out_alt for p in pts)
        assert fence.route_inside([plan.spawn_pads[n]] + [p[:2] for p in pts])


def test_home_route_passes_the_gate(plan):
    s = plan.name_of("surveyor", 5)
    wp = working_point(plan, s, plan.y_turn)
    r = home_route(plan, s, wp, plan.y_turn, plan.home_pads[s])
    assert r[0] == (plan.x_near, plan.y_turn)                   # along the line first
    assert r[-2][0] == pytest.approx(plan.gate_x) and r[-1] == plan.home_pads[s]
    assert abs(r[-2][1]) <= plan.track_m


def test_chain_checks_in_plan(plan):
    c = plan.info["relay_chain_check"]
    assert plan.info["relay_chain_problems"] == []
    assert c["max_hop_n"] <= 85.0 and c["max_hop_n_minus_1"] <= 95.0 and c["min_sep_m"] >= 25.0


def test_timeline_sortie2_backwards_and_within_cap(plan):
    tl = plan.sorties["timeline"]
    cap = M["plan_fraction"] * PARAMS["T_MAX_BATTERY"] * 60
    assert tl["problems"] == []
    assert max(tl["s1"]["sortie_s"].values()) <= cap
    assert max(tl["s2"]["sortie_s_at_limit"].values()) <= cap
    s2_start = tl["s2"]["launch_abs"] + tl["s2"]["start_rel"]
    assert s2_start == pytest.approx(M["sortie2_sweep_from_s"] - M["sortie2_launch_slack_s"], abs=0.5)
    assert tl["s2"]["sweep_until_abs_limit"] >= M["last_marker_s"] + tl["cycle_s"]
    for n, t in tl["s1"]["landing_rel"].items():                # swap done before sortie-2 take-off
        assert 100.0 + t + M["swap_s"] <= tl["s2"]["launch_abs"] + tl["s2"]["takeoff_rel"][n] + 1e-6
    assert "S1 off" in plan.info["timeline_text"]


def test_plan_refused_when_the_battery_is_too_short():
    with pytest.raises(PlanError):
        plan_mission(CFG, dict(PARAMS, T_MAX_BATTERY=12), kit_manifest(14), t_start=100.0)


def test_plan_follows_r_comm():
    p = plan_mission(CFG, dict(PARAMS, R_COMM=150), kit_manifest(24), t_start=100.0)
    assert p.info["relays"] < 4


def test_speed_values_d48g():
    assert CFG["speed_mps"] <= 10.0 and M["speed_ceiling_mps"] <= CFG["speed_limit_mps"] == 10.0
    assert M["recall_speed_mps"] <= 10.0
