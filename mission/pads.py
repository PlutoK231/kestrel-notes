"""
pads.py - the pads at the GCS (task T7r2, D48 a, D51). Pure functions, unit-tested in
mission/tests/test_t7r2_pads.py.

The kit lays the pads out as a grid of rows (x) and 6 columns (y -15, -9, -3, 3, 9, 15; we
number the columns 1-6 from y -15) and spawns drone i on pad i, nearest-the-forest row
first. R_SAFE (20 m) holds between AIRBORNE drones everywhere, also over the pads (D48 a),
so two drones may take off or land at the same time only if their pads are at least
pair_sep_m (24 m) apart: columns 1 & 5, 2 & 6 and 1 & 6. Otherwise one at a time.

D51 re-homing: after sortie 1 every formation drone lands on a pad in columns 1, 2, 5, 6
(16 pads), assigned so that drones next to each other in the landing order (the trickle
recall) are always on a "pair" of pads. Sortie 2 launches in the reverse order, so its
launch pairs and its final landing pairs work too. Columns 3 and 4 keep the failure spare.
"""

import math


def columns(pads):
    """{pad (x, y): column number 1..} by y, from the lowest y (column 1)."""
    ys = sorted({round(p[1], 3) for p in pads})
    return {tuple(p): ys.index(round(p[1], 3)) + 1 for p in pads}


def rows(pads):
    """{pad: row number 1..}, row 1 = nearest the forest (largest x)."""
    xs = sorted({round(p[0], 3) for p in pads}, reverse=True)
    return {tuple(p): xs.index(round(p[0], 3)) + 1 for p in pads}


def can_pair(a, b, sep_m):
    """May drones on pads a and b take off or land at the same time? (D51)"""
    return math.dist(a, b) >= sep_m - 1e-9


def choose_spare(spawn, spare_cols, n_spares=1):
    """The failure spare(s): drones spawned on pads in columns spare_cols (3, 4), nearest
    the forest first, then lowest y. Returns a list of names."""
    col, row = columns(spawn.values()), rows(spawn.values())
    cands = sorted((n for n, p in spawn.items() if col[tuple(p)] in spare_cols),
                   key=lambda n: (row[tuple(spawn[n])], spawn[n][1]))
    if len(cands) < n_spares:
        raise ValueError(f"no drone spawned on a column {spare_cols} pad for the spare")
    return cands[:n_spares]


def column_sequence(n, col_y, cap, sep_m, prefer_sep_m=None):
    """A list of n column numbers (from col_y: {column: y}) such that every two neighbours
    in the list are pair columns (|dy| >= sep_m) and no column is used more than cap times.
    Depth-first search; columns with the most room left are tried first. prefer_sep_m (T11-6):
    among the allowed next columns, those this far from the last one first."""
    cols = sorted(col_y)
    ok = {(a, b) for a in cols for b in cols if a != b and abs(col_y[a] - col_y[b]) >= sep_m - 1e-9}
    pref = ok if prefer_sep_m is None else \
        {(a, b) for a in cols for b in cols if a != b and abs(col_y[a] - col_y[b]) >= prefer_sep_m - 1e-9}
    used = {c: 0 for c in cols}
    seq = []

    def dfs():
        if len(seq) == n:
            return True
        cand = [c for c in cols if used[c] < cap and (not seq or (seq[-1], c) in ok)]
        cand.sort(key=lambda c: (bool(seq) and (seq[-1], c) not in pref, -(cap - used[c]),
                                 -sum((c, d) in ok for d in cols), c))
        for c in cand:
            seq.append(c)
            used[c] += 1
            if dfs():
                return True
            seq.pop()
            used[c] -= 1
        return False

    if not dfs():
        raise ValueError(f"cannot give {n} drones pads in columns {cols} with every neighbour pair "
                         f">= {sep_m} m apart")
    return seq


def landing_pads(order, grid, home_cols, sep_m):
    """D51 re-homing. order: drone names in LANDING order (the trickle order). grid: every pad
    (x, y) of the kit's grid. Returns {name: (x, y)}: consecutive drones in `order` get pads
    in pair columns; within a column the first lander takes the row furthest from the forest
    (so the drones that land last - and launch first in sortie 2 - are nearest the corridor).
    T11-6: more drones than the home columns hold (the 1 km world: 17-18 in the formation,
    16 pads in columns 1, 2, 5, 6) -> every column, and the drones that cannot get a pair column
    next to their neighbour land on their own (pair_groups never groups pads that cannot pair)."""
    col = columns(grid)
    row = rows(grid)
    cols_all = sorted(set(col.values()))
    by_col = {}
    for p in grid:
        if col[tuple(p)] in home_cols:
            by_col.setdefault(col[tuple(p)], []).append(tuple(p))
    cap = min(len(v) for v in by_col.values())
    if len(order) > cap * len(by_col):
        by_col = {}
        for p in grid:
            by_col.setdefault(col[tuple(p)], []).append(tuple(p))
        cap = min(len(v) for v in by_col.values())
        if len(order) > cap * len(by_col):
            raise ValueError(f"{len(order)} drones but only {cap * len(by_col)} pads in columns {cols_all}")
    for c in by_col:
        by_col[c].sort(key=lambda p: -row[p])          # furthest row first
    col_y = {c: by_col[c][0][1] for c in by_col}
    try:
        seq = column_sequence(len(order), col_y, cap, sep_m)
    except ValueError:
        seq = column_sequence(len(order), col_y, cap, 0.0, prefer_sep_m=sep_m)
    out, taken = {}, {c: 0 for c in by_col}
    for name, c in zip(order, seq):
        out[name] = by_col[c][taken[c]]
        taken[c] += 1
    return out


def pair_groups(order, pads, sep_m, max_group=2):
    """Launch (or landing) groups that keep the order: consecutive drones whose pads may be
    used together form a group of up to max_group. Returns [[names]]."""
    groups, cur = [], []
    for n in order:
        if cur and (len(cur) >= max_group or not all(can_pair(pads[n], pads[m], sep_m) for m in cur)):
            groups.append(cur)
            cur = []
        cur.append(n)
    if cur:
        groups.append(cur)
    return groups


def track_y(pad, track_m):
    """The transit track (y) a drone flies at 45 m between its pad and the forest: -track_m
    for pads at y < 0, +track_m otherwise (two tracks 2 x track_m apart, inside the corridor)."""
    return -track_m if pad[1] < 0 else track_m


def gate_y(pad, track_m):
    """Where a drone coming home leaves the corridor for its pad: its pad's y, but no further
    out than the tracks (so paired drones' paths stay >= 21 m apart sideways)."""
    return max(-track_m, min(track_m, pad[1]))
