"""T12-C14: the launch breach of the packaged camera run (b66b8b89, 19.97 m at 173.4 s), as unit tests.
Numbers are that run's telemetry. No simulator."""
import math
from types import SimpleNamespace

import pytest

from mission.agents.sortie import stack_floor_ceiling, stack_rest_height, stack_target_step
from mission.agents.sortie_gcs import SortieGcs
from mission.settings import load_config

NEED, PAIR = 27.0, 23.5


def test_a_drone_above_its_ceiling_is_counted_at_the_ceiling():
    assert stack_rest_height(32.2, 26.1, True, 4.0) == 26.1


def test_one_that_has_not_stood_still_is_counted_lower_by_the_overshoot():
    assert stack_rest_height(32.2, 74.0, False, 4.0) == pytest.approx(28.2)
    assert stack_rest_height(28.1, 74.0, True, 4.0) == 28.1


def test_it_does_not_come_down_onto_the_drone_below():
    # 9 holds 28.1 m with a ceiling of 26.1; 5 is on its way up, 6 m to the side, at 4.2 m
    c = stack_floor_ceiling(28.1, 26.1, [(4.2, 6.0)], NEED, PAIR)
    assert c == pytest.approx(28.1)                        # it stays (4.2 + 26.3 is above it already)
    zt = 28.1
    for _ in range(50):
        zt, _w = stack_target_step(zt, 0.0, c, 5.0, 2.0, 0.1)
    assert zt == pytest.approx(28.1)


def test_it_comes_down_as_far_as_the_drone_below_allows_and_up_freely():
    floor = 0.5 + math.sqrt(NEED ** 2 - 36.0)
    assert stack_floor_ceiling(32.2, 26.1, [(0.5, 6.0)], NEED, PAIR) == pytest.approx(max(26.1, floor))
    assert stack_floor_ceiling(28.1, 60.0, [(4.2, 6.0)], NEED, PAIR) == 60.0
    assert stack_floor_ceiling(32.2, 26.1, [(4.2, 30.0)], NEED, PAIR) == 26.1      # (its column is far away)
    assert stack_floor_ceiling(32.2, 26.1, [], NEED, PAIR) == 26.1


def gcs(rows, now=165.5):
    """A SortieGcs reduced to what stack_clear reads. rows: name -> (x, y, z, vz, state)."""
    g = SortieGcs.__new__(SortieGcs)
    cfg = load_config()
    g.cfg, g.mcfg, g.params, g.t = cfg, dict(cfg["mission"], launch_stack_margin_m=7.0), {"R_SAFE": 20.0}, now
    tab = {n: SimpleNamespace(x=r[0], y=r[1], z=r[2], vz=r[3], state=r[4]) for n, r in rows.items()}
    g.table = SimpleNamespace(get=tab.get)
    g.st, g.alive = (lambda n: tab[n].state if n in tab else "ground"), (lambda ns: [n for n in ns if n in tab])
    g.clock, g.drones, g.plan = (lambda: g.t), list(tab), SimpleNamespace(out_alt=74.0)
    g.pad_of, g._stack_moving, g.tab = (lambda n: (-612.0, 3.0)), {}, tab
    return g


RUN = {"4": (-612.5, -3.0, 50.1, -0.2, "taking_off"), "9": (-618.4, 2.5, 32.19, -0.10, "taking_off")}


def test_the_gcs_does_not_release_the_next_drone_at_the_top_of_an_overshoot():
    g = gcs(RUN)
    old = math.dist((-618.4, 2.5, 32.19), (-612.0, 3.0, float(g.mcfg.get("takeoff_handoff_m", 6.0))))
    assert old >= 26.9                                      # the old rule said: clear
    assert g.stack_clear(["9"], [["5"]]) is False


def test_the_gcs_releases_once_the_drone_ahead_is_really_high_and_still():
    g = gcs({"9": (-618.4, 2.5, 60.0, 0.0, "taking_off")})
    assert g.stack_clear(["9"], [["5"]]) is True


def test_a_steadily_climbing_drone_is_counted_where_it_is():
    g = gcs({"9": (-618.4, 2.5, 33.0, 4.8, "taking_off")})
    assert g.stack_clear(["9"], [["5"]]) is True


def test_a_drone_just_stopped_must_stand_still_before_it_counts():
    g = gcs({"9": (-618.4, 2.5, 34.0, 0.9, "taking_off")})
    assert g.stack_clear(["9"], [["5"]]) is False           # 34 - 4 = 30: 25 m from the hand-off point
    g.tab["9"].vz, g.t = 0.0, g.t + 1.0
    assert g.stack_clear(["9"], [["5"]]) is False
    g.t += 1.5
    assert g.stack_clear(["9"], [["5"]]) is True
