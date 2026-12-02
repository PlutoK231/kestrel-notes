"""
chain.py - the relay chain of task T7r2 (D46, D50). Pure geometry: no simulator, no radio.
Unit-tested in mission/tests/test_t7r2_chain.py.

The chain links the GCS antenna to the westmost surveyor (the west end of the line). D50:

  * PATH   the shortest path from the GCS antenna (-365, 0) to the west-end surveyor that
           stays plan_margin_m (5 m) inside the corridor geofence (D48 c). Straight when it
           can be; otherwise it bends round the corridor exit (-250, +-21), 5 m inside the
           fence. chain_path() works for any fence polygon: it pulls a "taut string" round
           the fence's inward corners (each corner rounded with the 5 m margin).
  * PLACE  n relays evenly spaced along the path (relay k at k/(n+1) of its length), all at
           the work height (20 m). The FIRST relay stays at least pad_clear_m (30 m)
           horizontally from every pad: if the even spot is closer, it moves out along the
           path to the first point that is 30 m clear, and the others re-space evenly
           between it and the surveyor (D50; Manager's numbers: shortest hop 26.2 m).
  * COUNT  the fewest relays that keep every hop <= hop_margin x R_COMM (95 m) over the
           WHOLE sweep after one relay is lost (the survivors re-space evenly for n - 1).
  * CHECK  every hop at every line position (both turn rows, the bend), for n and n - 1
           relays, and every relay-relay and relay-surveyor distance >= R_SAFE + 5 m.
  * TWO LOSSES  the turn rows come in (pull_in_turn()) until every hop with n - 2 relays
           is <= 95 m again.

Every relay computes its own place from the shared sweep schedule (where the west end of
the line is at time t) with relay_point(); its speed feed-forward is the change of that
point over time (Stage 1 3b.2: proportional to the line's motion, never the neighbours'
average).
"""

import math
from functools import lru_cache

from mission.planner import PlanError


# ---------------------------------------------------------------------------
# Polylines
# ---------------------------------------------------------------------------
def length(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def point_at(pts, s):
    """(x, y) at arc length s along the polyline (clamped to its ends)."""
    if s <= 0:
        return tuple(pts[0])
    for a, b in zip(pts, pts[1:]):
        L = math.dist(a, b)
        if s <= L and L > 0:
            f = s / L
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
        s -= L
    return tuple(pts[-1])


def reversed_path(pts):
    return list(reversed(pts))


# ---------------------------------------------------------------------------
# PATH: shortest in-fence path (taut string round the fence's inward corners)
# ---------------------------------------------------------------------------
def _reflex_corners(polygon):
    """The polygon's inward-pointing ("reflex") corners: (corner, unit normal of the edge
    before it, unit normal of the edge after it), normals pointing INTO the polygon."""
    n = len(polygon)
    area = sum(polygon[i][0] * polygon[(i + 1) % n][1] - polygon[(i + 1) % n][0] * polygon[i][1] for i in range(n))
    ccw = area > 0
    out = []
    for i in range(n):
        a, c, b = polygon[i - 1], polygon[i], polygon[(i + 1) % n]
        cross = (c[0] - a[0]) * (b[1] - c[1]) - (c[1] - a[1]) * (b[0] - c[0])
        reflex = cross < 0 if ccw else cross > 0
        if not reflex:
            continue

        def inward(p, q):
            dx, dy = q[0] - p[0], q[1] - p[1]
            L = math.hypot(dx, dy)
            return (-dy / L, dx / L) if ccw else (dy / L, -dx / L)
        out.append((c, inward(a, c), inward(c, b)))
    return out


def corner_points(fence, margin, step_deg=10.0):
    """Points on the arc of radius `margin` round every inward corner of the fence (a little
    further out, so the straight pieces between them stay >= margin from the corner)."""
    pts = []
    half = math.radians(step_deg) / 2
    r = margin / math.cos(half) + 0.05
    for c, n1, n2 in _reflex_corners(fence.polygon):
        a1, a2 = math.atan2(n1[1], n1[0]), math.atan2(n2[1], n2[0])
        d = (a2 - a1 + math.pi) % (2 * math.pi) - math.pi
        k = max(1, int(math.ceil(abs(math.degrees(d)) / step_deg)))
        for j in range(k + 1):
            a = a1 + d * j / k
            pts.append((round(c[0] + r * math.cos(a), 3), round(c[1] + r * math.sin(a), 3)))
    return pts


class ChainPaths:
    """Shortest in-fence paths from one fixed start (the GCS antenna) to any end point.
    The visibility graph of the fixed points (start + corner arc points) is solved ONCE;
    each end point then only needs its own visibility to those points. Results are cached
    per end point rounded to `grid_m` (the line moves smoothly, so nearby queries reuse them)."""

    def __init__(self, fence, start_xy, margin=None, grid_m=0.25):
        self.fence = fence
        self.margin = fence.plan_margin_m if margin is None else margin
        self.start = tuple(start_xy)
        self.grid = grid_m
        self.nodes = [self.start] + [p for p in corner_points(fence, self.margin)
                                     if fence.inside(p[0], p[1], self.margin - 0.01)]
        # Dijkstra from the start over the fixed points
        n = len(self.nodes)
        vis = [[False] * n for _ in range(n)]
        for i in range(n):
            for j in range(i + 1, n):
                vis[i][j] = vis[j][i] = self._visible(self.nodes[i], self.nodes[j])
        dist, prev, done = [math.inf] * n, [None] * n, [False] * n
        dist[0] = 0.0
        for _ in range(n):
            i = min((k for k in range(n) if not done[k]), key=lambda k: dist[k], default=None)
            if i is None or dist[i] == math.inf:
                break
            done[i] = True
            for j in range(n):
                if vis[i][j] and dist[i] + math.dist(self.nodes[i], self.nodes[j]) < dist[j] - 1e-9:
                    dist[j], prev[j] = dist[i] + math.dist(self.nodes[i], self.nodes[j]), i
        self.dist, self.prev = dist, prev
        self._cache = {}

    def _visible(self, a, b):
        return self.fence.segment_inside(a, b, self.margin)

    def _chain(self, i):
        out = []
        while i is not None:
            out.append(self.nodes[i])
            i = self.prev[i]
        return list(reversed(out))

    def path(self, end_xy):
        """The polyline [start, (bends), end]. Raises PlanError if no in-fence path exists."""
        key = (round(end_xy[0] / self.grid), round(end_xy[1] / self.grid))
        hit = self._cache.get(key)
        if hit is None:
            q = (key[0] * self.grid, key[1] * self.grid)
            best = None
            # Shortest first: the first fixed point that can see the end point wins.
            cands = sorted((self.dist[i] + math.dist(p, q), i) for i, p in enumerate(self.nodes)
                           if self.dist[i] < math.inf)
            for total, i in cands:
                if self._visible(self.nodes[i], q):
                    best = (total, i)
                    break
            if best is None:
                raise PlanError(f"no path inside the fence from {self.start} to {end_xy}")
            hit = self._chain(best[1])
            if len(self._cache) > 5000:        # small: the line moves on (T7r2: big caches
                self._cache.clear()            # made the garbage collector pause the program)
            self._cache[key] = hit
        return hit + [tuple(end_xy)]


# ---------------------------------------------------------------------------
# PLACE
# ---------------------------------------------------------------------------
def first_clear_s(path, pads, clear_m):
    """Smallest arc length s along `path` from which the point is >= clear_m horizontally
    from every pad (and stays so along the first leg). 0 if the start is already clear."""
    a, b = path[0], path[1]
    L = math.dist(a, b)
    ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
    s_min = 0.0
    for px, py in pads:
        along = (px - a[0]) * ux + (py - a[1]) * uy
        perp = abs(-(px - a[0]) * uy + (py - a[1]) * ux)
        if perp < clear_m:
            s_min = max(s_min, along + math.sqrt(clear_m * clear_m - perp * perp))
    if s_min <= L:
        return s_min
    s = L                                             # rare: walk the rest of the path
    total = length(path)
    while s < total:
        p = point_at(path, s)
        if all(math.dist(p, q) >= clear_m for q in pads):
            return s
        s += 0.5
    raise PlanError("no point of the relay path is clear of the pads")


def relay_arcs(path_len, n, s_min):
    """Arc lengths of the n relays (D50): evenly k/(n+1); if the first would be closer than
    s_min (the 30 m pad rule), it sits at s_min and the rest re-space evenly after it."""
    if n <= 0:
        return []
    s = [k * path_len / (n + 1) for k in range(1, n + 1)]
    if s[0] < s_min:
        s = [s_min + (k - 1) * (path_len - s_min) / n for k in range(1, n + 1)]
    return s


def adjust_arcs(arcs, forbidden, clear, s_lo):
    """T7r2: relay arcs kept `clear` metres (along the path) from every arc in `forbidden` (the
    last heard places of relays suspected but not yet confirmed lost: they may still be flying
    there with a dead radio), and from each other. Deterministic, so every relay computes the
    same set: a relay inside a forbidden zone moves to its edge on its own side; then, from the
    outer end inwards, a relay too close to the next one moves inward; if the first one ends up
    below s_lo (the 30 m pad rule), the set is pushed outward again from it."""
    a = list(arcs)
    for sd in forbidden:
        for i, v in enumerate(a):
            if abs(v - sd) < clear:
                a[i] = sd - clear if v < sd else sd + clear
    for i in range(len(a) - 2, -1, -1):
        if a[i + 1] - a[i] < clear:
            a[i] = a[i + 1] - clear
    if a and a[0] < s_lo:
        a[0] = s_lo
        for i in range(1, len(a)):
            a[i] = max(a[i], a[i - 1] + clear)
    return a


class Chain:
    """Everything one relay (or the planner) needs to place relays: the fence-aware paths
    from the GCS antenna, the pads (30 m rule), the heights."""

    def __init__(self, fence, gcs_xyz, pads, alt, pad_clear_m):
        self.gcs = tuple(gcs_xyz)
        self.alt = float(alt)
        self.pads = [tuple(p) for p in pads]
        self.pad_clear_m = float(pad_clear_m)
        self.paths = ChainPaths(fence, self.gcs[:2])
        self._smin = {}

    def path(self, end_xy):
        return self.paths.path(end_xy)

    def s_min(self, path):
        key = (round(path[1][0], 2), round(path[1][1], 2))     # depends only on the first leg
        if key not in self._smin:
            if len(self._smin) > 5000:
                self._smin.clear()
            self._smin[key] = first_clear_s(path, self.pads, self.pad_clear_m)
        return self._smin[key]

    def points(self, end_xy, n):
        """[(x, y, z)] of n relays (rank 0 = nearest the GCS) for the line's west end at end_xy."""
        p = self.path(end_xy)
        return [point_at(p, s) + (self.alt,) for s in relay_arcs(length(p), n, self.s_min(p))]

    def point(self, end_xy, rank, n):
        return self.points(end_xy, n)[rank]

    def hops(self, end_xy, n):
        """3D hop lengths GCS antenna -> relay 1 -> ... -> relay n -> west-end surveyor."""
        pts = [self.gcs] + self.points(end_xy, n) + [tuple(end_xy[:2]) + (self.alt,)]
        return [math.dist(a, b) for a, b in zip(pts, pts[1:])]


# ---------------------------------------------------------------------------
# COUNT and CHECK over the whole sweep
# ---------------------------------------------------------------------------
def sweep_ys(y_turn, step_m=1.0):
    n = max(2, int(math.ceil(2 * y_turn / step_m)))
    return [-y_turn + 2 * y_turn * k / n for k in range(n + 1)]


def worst_hop(chain, x_end, y_turn, n, step_m=1.0):
    """(longest hop, y where) over every line position y in [-y_turn, y_turn]."""
    return max((max(chain.hops((x_end, y), n)), y) for y in sweep_ys(y_turn, step_m))


def relay_count(chain, x_end, y_turn, hop_limit_m, max_relays=12):
    """D50: the fewest relays n such that after losing one (n - 1, re-spaced evenly) every
    hop stays <= hop_limit_m over the whole sweep."""
    for n in range(1, max_relays + 1):
        if worst_hop(chain, x_end, y_turn, n - 1)[0] <= hop_limit_m + 1e-9:
            return n
    raise PlanError(f"more than {max_relays} relays needed")


def check_chain(chain, lane_xs, y_turn, n, hop_limit_m, no_loss_limit_m, min_sep_m, step_m=1.0):
    """The planner's check (task 2.3) at every line position. Returns a dict of the worst
    numbers and a list of problems (empty = the chain plan is good):
      * n relays: every hop <= no_loss_limit_m (85 m, no distance loss) and <= hop_limit_m;
      * n - 1 relays (any one lost, survivors re-spaced): every hop <= hop_limit_m (95 m);
      * every relay-relay and relay-surveyor distance (3D, all surveyors) >= min_sep_m, for
        n and n - 1 relays;
      * every relay inside the fence with the planning margin."""
    x_end = lane_xs[0]
    out = {"n": n, "max_hop_n": 0.0, "max_hop_n_minus_1": 0.0, "min_sep_m": math.inf, "min_hop_n": math.inf}
    problems = []
    fence = chain.paths.fence
    for y in sweep_ys(y_turn, step_m):
        for m in (n, n - 1):
            if m < 0:
                continue
            pts = chain.points((x_end, y), m)
            hops = chain.hops((x_end, y), m)
            key = "max_hop_n" if m == n else "max_hop_n_minus_1"
            out[key] = max(out[key], max(hops))
            if m == n:
                out["min_hop_n"] = min(out["min_hop_n"], min(hops[1:]) if len(hops) > 1 else math.inf)
            surveyors = [(x, y, chain.alt) for x in lane_xs]
            for i, p in enumerate(pts):
                if not fence.inside(p[0], p[1]):
                    problems.append(f"relay {i + 1}/{m} outside the fence margin at y={y:.0f}")
                for q in pts[i + 1:] + surveyors:
                    out["min_sep_m"] = min(out["min_sep_m"], math.dist(p, q))
    if out["max_hop_n"] > no_loss_limit_m + 1e-9:
        problems.append(f"longest hop with {n} relays {out['max_hop_n']:.1f} m > {no_loss_limit_m:.1f} m")
    if out["max_hop_n_minus_1"] > hop_limit_m + 1e-9:
        problems.append(f"longest hop after one loss {out['max_hop_n_minus_1']:.1f} m > {hop_limit_m:.1f} m")
    if out["min_sep_m"] < min_sep_m - 1e-9:
        problems.append(f"relay distance {out['min_sep_m']:.1f} m < R_SAFE + 5 = {min_sep_m:.1f} m")
    return {k: (round(v, 2) if isinstance(v, float) else v) for k, v in out.items()}, problems


def pull_in_turn(chain, x_end, y_turn, n, hop_limit_m, step_m=1.0):
    """D50 second loss: the largest turn row y' <= y_turn (0.5 m steps) with every hop
    <= hop_limit_m for n relays over the sweep [-y', y']. (Path length grows with |y|, so
    checking the turn row itself is enough; the sweep check confirms it.)"""
    y = y_turn
    while y > 0:
        if max(chain.hops((x_end, y), n)) <= hop_limit_m + 1e-9 and \
                max(chain.hops((x_end, -y), n)) <= hop_limit_m + 1e-9:
            if worst_hop(chain, x_end, y, n, step_m)[0] <= hop_limit_m + 1e-9:
                return y
        y -= 0.5
    raise PlanError(f"no turn row keeps every hop <= {hop_limit_m} m with {n} relays")


def gap_free_share(chain, x_end, y_turn, n, r_comm, step_m=1.0):
    """For the report: the share of line positions at which losing ANY one relay leaves no
    radio gap before the survivors re-space (the two hops round the lost relay together
    <= R_COMM), and the |y| up to which that holds."""
    ok, limit = 0, None
    ys = sweep_ys(y_turn, step_m)
    for y in ys:
        pts = [chain.gcs] + chain.points((x_end, y), n) + [(x_end, y, chain.alt)]
        good = all(math.dist(pts[k - 1], pts[k + 1]) <= r_comm for k in range(1, n + 1))
        ok += good
    for y in sorted(set(abs(v) for v in ys)):
        pts_p = [chain.gcs] + chain.points((x_end, y), n) + [(x_end, y, chain.alt)]
        if all(math.dist(pts_p[k - 1], pts_p[k + 1]) <= r_comm for k in range(1, n + 1)):
            limit = y
        else:
            break
    return ok / len(ys), limit
