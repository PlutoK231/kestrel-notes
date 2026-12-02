"""
T7r2 relay chain tests (D46, D48 c, D50): fence polygon, in-fence path, relay placement with
the 30 m pad rule, relay count, whole-sweep hop checks, the two-loss pull-in.
python3 -m pytest mission/tests/test_t7r2_chain.py
"""

import math

import pytest

from mission.chain import (Chain, check_chain, gap_free_share, length, point_at, pull_in_turn, relay_arcs,
                           relay_count, worst_hop)
from mission.safety import fence_from_config
from mission.settings import load_config, load_params

CFG = load_config()
PARAMS = load_params(CFG["params_file"])
FENCE = fence_from_config(CFG)
GCS = (-365.0, 0.0, 2.0)
PADS = [(-356.0 - 6 * r, -15.0 + 6 * c) for r in range(4) for c in range(6)]     # the kit's 4 x 6 grid
X_NEAR, Y_TURN = -221.35, 229.12
LANES = [X_NEAR + 55.3375 * i for i in range(9)]
HOP = 0.95 * PARAMS["R_COMM"]


@pytest.fixture(scope="module")
def chain():
    return Chain(FENCE, GCS, PADS, CFG["survey_alt_m"], 30.0)


# ----- fence (D48 c) -----------------------------------------------------------------------
def test_fence_polygon_and_margin():
    assert FENCE.inside(-300, 0) and FENCE.inside(-300, 16) and not FENCE.inside(-300, 16.5)
    assert FENCE.inside(-245, 100) and not FENCE.inside(-246, 100)          # 5 m from x = -250
    assert FENCE.inside(-250, 15.9) and not FENCE.inside(-247.5, 18.5)      # round the corridor exit
    assert FENCE.segment_inside((-365, 0), (-221, 0))
    assert not FENCE.segment_inside((-365, 0), (-221, 200))                 # cuts the corner
    assert FENCE.violation(-300, 25, 20) and FENCE.violation(0, 0, 81) and FENCE.violation(-300, 0, 20) is None


# ----- path --------------------------------------------------------------------------------
def test_path_straight_when_it_can_be(chain):
    p = chain.path((X_NEAR, 0.0))
    assert p == [GCS[:2], (X_NEAR, 0.0)]


def test_path_bends_round_the_corridor_exit_and_stays_5m_inside(chain):
    for y in (229.12, -229.12, 100.0, 30.0):
        p = chain.path((X_NEAR, y))
        assert len(p) > 2                                          # bent
        assert FENCE.route_inside(p, 5.0 - 1e-6)
        bend = p[1]
        assert bend[0] == pytest.approx(-250, abs=1.5) and abs(bend[1]) == pytest.approx(16, abs=1.0)
        assert math.copysign(1, bend[1]) == math.copysign(1, y)


def test_path_is_symmetric(chain):
    a, b = chain.path((X_NEAR, 150.0)), chain.path((X_NEAR, -150.0))
    assert length(a) == pytest.approx(length(b))


# ----- placement ---------------------------------------------------------------------------
def test_relays_evenly_spaced_when_the_pad_rule_is_not_active(chain):
    y = 229.12
    p = chain.path((X_NEAR, y))
    s = relay_arcs(length(p), 4, chain.s_min(p))
    assert s == pytest.approx([length(p) * k / 5 for k in range(1, 5)])


def test_first_relay_30m_from_every_pad_and_rest_respaced(chain):
    pts = chain.points((X_NEAR, 0.0), 4)
    first = pts[0]
    assert min(math.dist(first[:2], q) for q in PADS) == pytest.approx(30.0, abs=0.05)
    hops = chain.hops((X_NEAR, 0.0), 4)
    assert hops[1:] == pytest.approx([26.2] * 4, abs=0.05)         # Manager's D50 number
    for y in [k * 10.0 for k in range(-23, 24)]:
        for n in (4, 3):
            for p in chain.points((X_NEAR, y), n):
                assert min(math.dist(p[:2], q) for q in PADS) >= 30.0 - 1e-6


def test_all_relays_at_work_height(chain):
    assert {p[2] for p in chain.points((X_NEAR, 120.0), 4)} == {CFG["survey_alt_m"]}


# ----- count and checks ---------------------------------------------------------------------
def test_relay_count_is_4(chain):
    assert relay_count(chain, X_NEAR, Y_TURN, HOP) == 4


def test_relay_count_follows_r_comm(chain):
    assert relay_count(chain, X_NEAR, Y_TURN, 0.95 * 150) < 4
    assert relay_count(chain, X_NEAR, Y_TURN, 0.95 * 80) > 4


def test_whole_sweep_check_passes_with_manager_numbers(chain):
    info, problems = check_chain(chain, LANES, Y_TURN, 4, HOP, 0.85 * PARAMS["R_COMM"],
                                 PARAMS["R_SAFE"] + 5, step_m=2.0)
    assert problems == []
    assert info["max_hop_n"] == pytest.approx(69.1, abs=0.6)        # Manager: 68.6
    assert info["max_hop_n_minus_1"] == pytest.approx(85.3, abs=0.7)    # Manager: 84.7
    assert info["min_sep_m"] == pytest.approx(26.2, abs=0.1)


def test_check_reports_a_too_long_hop(chain):
    _info, problems = check_chain(chain, LANES, Y_TURN, 3, HOP, 85.0, 25.0, step_m=5.0)
    assert any("after one loss" in p for p in problems)


def test_two_losses_pull_the_turn_rows_in(chain):
    y2 = pull_in_turn(chain, X_NEAR, Y_TURN, 2, HOP)
    assert 160 < y2 < 190                                           # Manager: about +-181 m
    assert worst_hop(chain, X_NEAR, y2, 2)[0] <= HOP
    assert max(chain.hops((X_NEAR, y2 + 1.0), 2)) > HOP


def test_no_radio_gap_at_a_loss_within_about_140m(chain):
    share, limit = gap_free_share(chain, X_NEAR, Y_TURN, 4, PARAMS["R_COMM"], step_m=2.0)
    assert limit == pytest.approx(140, abs=3) and share == pytest.approx(0.62, abs=0.03)


def test_point_at():
    assert point_at([(0, 0), (10, 0), (10, 10)], 15) == (10, 5)


def test_adjust_arcs_keeps_clear_of_a_suspect_and_of_each_other():
    from mission.chain import adjust_arcs
    a = adjust_arcs([38.9, 74.0, 109.2], [116.0], 25.0, 38.9)
    assert a[2] == pytest.approx(91.0)                       # out of the zone round 116
    assert a[2] - a[1] >= 25.0 - 1e-9 and a[1] - a[0] >= 25.0 - 1e-9
    assert adjust_arcs([40.0, 80.0], [200.0], 25.0, 38.9) == [40.0, 80.0]
