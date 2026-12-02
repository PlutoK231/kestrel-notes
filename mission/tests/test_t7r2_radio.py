"""
T7r2 radio tests (D46, D47, D50): hop limit, distance-dependent loss, kill switch.
No simulator needed:  python3 -m pytest mission/tests/test_t7r2_radio.py
"""

import pytest

from mission.radio import LIVE_PARAMS, Fragment, Message, distance_loss
from mission.settings import load_config
from mission.tests.test_radio import R, network, one_hop_loss, run

CFG = load_config()


def test_config_values_d46_d47():
    assert CFG["planner"]["hop_margin"] == 0.95                     # D46
    r = CFG["radio"]
    assert (r["dist_loss_start"], r["dist_loss_edge"], r["dist_loss_p_edge"]) == (0.85, 0.95, 0.30)
    for k in ("dist_loss_start", "dist_loss_edge", "dist_loss_p_edge"):
        assert k in LIVE_PARAMS                                         # live on the panel


@pytest.mark.parametrize("d,p", [(0, 0.0), (50, 0.0), (85, 0.0), (90, 0.15), (95, 0.30),
                                 (97.5, 0.65), (100, 1.0), (120, 1.0)])
def test_distance_loss_curve_at_r_comm_100(d, p):
    assert distance_loss(d, 100.0, 0.85, 0.95, 0.30) == pytest.approx(p)


def test_distance_loss_scales_with_r_comm():
    # Written as fractions of R_COMM: at R_COMM 150 the loss starts at 127.5 m.
    assert distance_loss(127.5, 150.0, 0.85, 0.95, 0.30) == 0.0
    assert distance_loss(142.5, 150.0, 0.85, 0.95, 0.30) == pytest.approx(0.30)


def test_distance_loss_is_monotonic():
    ps = [distance_loss(d / 10, 100.0, 0.85, 0.95, 0.30) for d in range(0, 1101)]
    assert all(a <= b + 1e-12 for a, b in zip(ps, ps[1:]))


@pytest.mark.parametrize("d,p", [(80.0, 0.0), (90.0, 0.15), (95.0, 0.30)])
def test_measured_one_hop_loss_follows_the_curve(d, p):
    medium, *_ = network({"A": (0, 0, 20), "B": (d, 0, 20)}, seed=7)
    medium.advance(0.0)
    assert one_hop_loss(medium, n=6000) == pytest.approx(p, abs=0.025)
    lost = medium.stats["TEST"].lost
    if p == 0:
        assert lost["distance"] == 0
    else:
        assert lost["distance"] > 0 and lost["ber"] == lost["extra"] == 0


def test_distance_loss_params_are_live():
    medium, *_ = network({"A": (0, 0, 20), "B": (90.0, 0, 20)}, seed=3)
    medium.set_param("dist_loss_start", 0.95)        # no distance loss up to 95 m now
    medium.advance(0.0)
    assert medium.params["dist_loss_start"] == 0.95
    assert one_hop_loss(medium, n=2000) == 0.0
    with pytest.raises(ValueError):
        medium.set_param("dist_loss_p_edge", 1.5)


def test_kill_switch_cuts_every_link_of_that_node():
    medium, stacks, inbox, clock = network({"A": (0, 0, 20), "B": (55, 0, 20), "C": (110, 0, 20)})
    medium.advance(0.0)
    assert medium.link_up("A", "B") and medium.link_up("B", "C")
    medium.kill("B")
    medium.advance(0.05)
    assert not medium.link_up("A", "B") and not medium.link_up("B", "C")
    stacks["A"].flood("HEARTBEAT", {"x": 1}, 80)
    run(medium, clock, 1.0)
    assert not inbox["B"] and not inbox["C"]          # B is deaf and cannot pass it on
    assert not medium.has_path("C", "A")
