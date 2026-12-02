"""
T7r2 pad tests (D48 a, D51): pairing 24 m apart, the spare on a column 3/4 pad, re-homing
to columns 1, 2, 5, 6 so that launches and landings go in pairs.
"""

import math

import pytest

from mission.pads import (can_pair, choose_spare, column_sequence, columns, gate_y, landing_pads, pair_groups,
                          rows, track_y)

GRID = [(-356.0 - 6 * r, -15.0 + 6 * c) for r in range(4) for c in range(6)]
SEP = 24.0


def kit_spawn(n):
    return {f"d{i}": GRID[i] for i in range(n)}


def test_columns_and_rows():
    col, row = columns(GRID), rows(GRID)
    assert [col[p] for p in GRID[:6]] == [1, 2, 3, 4, 5, 6]
    assert row[(-356.0, -15.0)] == 1 and row[(-374.0, 15.0)] == 4


@pytest.mark.parametrize("a,b,ok", [(1, 5, True), (2, 6, True), (1, 6, True), (2, 5, False), (1, 4, False),
                                    (3, 6, False), (5, 6, False)])
def test_pair_columns(a, b, ok):
    ys = {c: -15.0 + 6 * (c - 1) for c in range(1, 7)}
    assert can_pair((-356.0, ys[a]), (-362.0, ys[b]), SEP) == ok


def test_spare_is_on_a_column_3_or_4_pad():
    spawn = kit_spawn(14)
    (spare,) = choose_spare(spawn, (3, 4))
    assert columns(GRID)[spawn[spare]] in (3, 4) and spare == "d2"


def test_column_sequence_neighbours_are_pairs():
    ys = {1: -15.0, 2: -9.0, 5: 9.0, 6: 15.0}
    seq = column_sequence(13, ys, 4, SEP)
    assert len(seq) == 13 and max(seq.count(c) for c in ys) <= 4
    for a, b in zip(seq, seq[1:]):
        assert abs(ys[a] - ys[b]) >= SEP


def test_landing_pads_columns_1_2_5_6_unique_and_paired():
    order = [f"d{i}" for i in range(13)]
    pads = landing_pads(order, GRID, (1, 2, 5, 6), SEP)
    assert len(set(pads.values())) == 13
    col = columns(GRID)
    assert {col[p] for p in pads.values()} <= {1, 2, 5, 6}
    for a, b in zip(order, order[1:]):                     # landing pairs
        assert math.dist(pads[a], pads[b]) >= SEP
    rev = list(reversed(order))                             # sortie 2 launch order: pairs too
    for g in pair_groups(rev, pads, SEP):
        assert len(g) == 2 or g == rev[-1:]


def test_last_landers_nearest_the_corridor():
    order = [f"d{i}" for i in range(13)]
    pads = landing_pads(order, GRID, (1, 2, 5, 6), SEP)
    row = rows(GRID)
    col = columns(GRID)
    for c in (1, 2, 5, 6):
        in_col = [n for n in order if col[pads[n]] == c]
        assert [row[pads[n]] for n in in_col] == sorted((row[pads[n]] for n in in_col), reverse=True)


def test_pair_groups_keep_order_and_split_close_pads():
    pads = {"a": (0, -15), "b": (0, 9), "c": (0, -9), "d": (0, -3)}
    assert pair_groups(["a", "b", "c", "d"], pads, SEP) == [["a", "b"], ["c"], ["d"]]


def test_tracks_inside_the_corridor_and_paired_tracks_24m_apart():
    for p in GRID:
        assert abs(track_y(p, 12.0)) == 12.0 <= 16.0
    assert track_y((-356, -15), 12) - track_y((-356, 9), 12) == -24
    assert gate_y((-356, -15), 12) == -12 and gate_y((-356, -9), 12) == -9
