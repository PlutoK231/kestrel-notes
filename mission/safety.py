"""
safety.py - safety checks (SPEC section 11).

Task T3 needs only the geofence: a box in ENU metres (x east, y north,
z up, from the forest centre). Every target the flight library sends is
checked against it first. The separation check is added in a later task.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Geofence:
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_max: float

    @classmethod
    def from_config(cls, cfg):
        """Build from the 'geofence' block of mission.yaml."""
        g = cfg["geofence"]
        return cls(float(g["x_min"]), float(g["x_max"]),
                   float(g["y_min"]), float(g["y_max"]), float(g["z_max"]))

    def violation(self, x, y, z):
        """Return None if (x, y, z) is inside the fence, otherwise a short
        sentence saying which side it crosses. The ground (z below 0) is not
        a fence side: a drone on its pad is inside."""
        problems = []
        if x < self.x_min:
            problems.append(f"x {x:.1f} < {self.x_min:g}")
        if x > self.x_max:
            problems.append(f"x {x:.1f} > {self.x_max:g}")
        if y < self.y_min:
            problems.append(f"y {y:.1f} < {self.y_min:g}")
        if y > self.y_max:
            problems.append(f"y {y:.1f} > {self.y_max:g}")
        if z > self.z_max:
            problems.append(f"z {z:.1f} > {self.z_max:g}")
        return "outside geofence: " + ", ".join(problems) if problems else None

    def contains(self, x, y, z):
        return self.violation(x, y, z) is None


# ---------------------------------------------------------------------------
# T7r2 (D48 c): the organisers' geofence is NOT a box. It is the forest square plus a
# narrow strip (the "corridor") from the forest's west edge to the GCS:
#     forest   x -250 ... +250, y -250 ... +250
#     corridor x -380 ... -250, y  -21 ...  +21
# together one polygon with 8 corners. No height limit was given; we keep z <= 80 m
# [ASSUMPTION, asked]. We PLAN with a 5 m inner margin (plan_margin_m): every planned
# point and route must be at least that far inside. Targets sent to the autopilot are
# refused only if they are outside the fence itself (margin 0).
# ---------------------------------------------------------------------------
def _seg_dist(p, a, b):
    """Distance from point p to the segment a-b (2D)."""
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L2 = dx * dx + dy * dy
    f = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(ax + f * dx - p[0], ay + f * dy - p[1])


def _segments_cross(a, b, c, d):
    """True if the 2D segments a-b and c-d intersect (touching counts)."""
    def orient(p, q, r):
        v = (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
        return 0 if abs(v) < 1e-12 else (1 if v > 0 else -1)

    def on(p, q, r):
        return min(p[0], q[0]) - 1e-9 <= r[0] <= max(p[0], q[0]) + 1e-9 and \
            min(p[1], q[1]) - 1e-9 <= r[1] <= max(p[1], q[1]) + 1e-9
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    if o1 != o2 and o3 != o4:
        return True
    return ((o1 == 0 and on(a, b, c)) or (o2 == 0 and on(a, b, d)) or (o3 == 0 and on(c, d, a))
            or (o4 == 0 and on(c, d, b)))


class CorridorFence:
    """A polygon fence (any simple polygon) with a height limit. Same violation() and
    contains() as Geofence, plus the inner-margin checks the planner uses."""

    def __init__(self, polygon, z_max, plan_margin_m=0.0):
        self.polygon = [tuple(map(float, p)) for p in polygon]
        self.z_max = float(z_max)
        self.plan_margin_m = float(plan_margin_m)
        self.edges = list(zip(self.polygon, self.polygon[1:] + self.polygon[:1]))

    @classmethod
    def from_config(cls, cfg):
        g = cfg["geofence"]
        return cls(fence_polygon(cfg), g["z_max"], g.get("plan_margin_m", 0.0))

    def __eq__(self, other):
        return (isinstance(other, CorridorFence) and self.polygon == other.polygon
                and self.z_max == other.z_max and self.plan_margin_m == other.plan_margin_m)

    def inside_xy(self, x, y):
        """Point in polygon (ray casting); points on the boundary count as inside."""
        if self.edge_distance(x, y) < 1e-9:
            return True
        inside = False
        for (x1, y1), (x2, y2) in self.edges:
            if (y1 > y) != (y2 > y):
                xc = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
                if xc > x:
                    inside = not inside
        return inside

    def edge_distance(self, x, y):
        """Distance (m) from (x, y) to the nearest fence side."""
        return min(_seg_dist((x, y), a, b) for a, b in self.edges)

    def depth(self, x, y):
        """How far inside the fence (x, y) is (negative: outside)."""
        d = self.edge_distance(x, y)
        return d if self.inside_xy(x, y) else -d

    def inside(self, x, y, margin=None):
        """True if (x, y) is at least `margin` (default plan_margin_m) inside."""
        m = self.plan_margin_m if margin is None else margin
        return self.depth(x, y) >= m - 1e-9

    def segment_inside(self, a, b, margin=None, step_m=None):
        """True if every point of the straight segment a-b (2D) is `margin` inside. Exact:
        both ends inside, and the segment stays `margin` from every fence side (the
        distance between two segments is 0 if they cross, else the least of the four
        end-to-segment distances). step_m is ignored (kept for old callers)."""
        m = self.plan_margin_m if margin is None else margin
        a, b = (a[0], a[1]), (b[0], b[1])
        if not (self.inside_xy(*a) and self.inside_xy(*b)):
            return False
        for p, q in self.edges:
            if _segments_cross(a, b, p, q):
                return m <= 0
            d = min(_seg_dist(a, p, q), _seg_dist(b, p, q), _seg_dist(p, a, b), _seg_dist(q, a, b))
            if d < m - 1e-9:
                return False
        return True

    def route_inside(self, points, margin=None, step_m=1.0):
        return all(self.segment_inside(p, q, margin, step_m) for p, q in zip(points, points[1:]))

    def push_inside(self, x, y, margin=None):
        """(x, y) moved the least distance that puts it `margin` inside (unchanged if it is
        already): away from the nearest fence side or corner. Used for small corrections
        only (a smoothed relay place that cut a corner by a metre or two)."""
        m = self.plan_margin_m if margin is None else margin
        for _ in range(4):
            d = self.depth(x, y)
            if d >= m - 1e-9:
                break
            best = None
            for a, b in self.edges:                   # the nearest boundary point
                ax, ay = a
                dx, dy = b[0] - ax, b[1] - ay
                L2 = dx * dx + dy * dy
                f = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
                q = (ax + f * dx, ay + f * dy)
                dist = math.hypot(x - q[0], y - q[1])
                if best is None or dist < best[0]:
                    best = (dist, q)
            dist, q = best
            if dist < 1e-9:
                break
            ux, uy = (x - q[0]) / dist, (y - q[1]) / dist
            if d < 0:                                 # outside: go through the boundary
                ux, uy = -ux, -uy
            x, y = q[0] + ux * m * 1.001, q[1] + uy * m * 1.001
        return x, y

    def violation(self, x, y, z):
        """None if inside, otherwise a short sentence (same style as Geofence)."""
        problems = []
        if not self.inside_xy(x, y):
            problems.append(f"({x:.1f}, {y:.1f}) is {self.edge_distance(x, y):.1f} m outside the corridor/forest polygon")
        if z > self.z_max:
            problems.append(f"z {z:.1f} > {self.z_max:g}")
        return "outside geofence: " + ", ".join(problems) if problems else None

    def contains(self, x, y, z):
        return self.violation(x, y, z) is None


def corridor_shape(cfg):
    """T9 Rev 2 (D55): which corridor the mission uses. geofence.corridor_shape is 'v', 'strip'
    or 'auto' (the default): auto = 'v' for mission.mode inflight (in-flight swaps, D55) and
    'strip' for everything else (the two-sortie mission keeps the organisers' +-21 m, D48 c)."""
    g = cfg.get("geofence", {})
    shape = g.get("corridor_shape", "auto")
    if shape == "auto":
        shape = "v" if cfg.get("mission", {}).get("mode") == "inflight" else "strip"
    if shape not in ("v", "strip"):
        raise ValueError(f"geofence.corridor_shape must be v, strip or auto, not {shape!r}")
    return shape


def fence_area(cfg):
    """T11 (D72): geofence.area "rectangle" (the whole rectangle from the apron's rear edge to the
    forest's east edge, the owner's decision) or "corridor" (the organisers' rule of 21 Nov: the
    forest + the strip / D55 V, by corridor_shape). A config without derived world keys (no
    geofence.rectangle: an old test config) is "corridor"."""
    g = cfg.get("geofence", {})
    area = g.get("area", "corridor")
    if area not in ("rectangle", "corridor"):
        raise ValueError(f"geofence.area must be rectangle or corridor, not {area!r}")
    return "rectangle" if area == "rectangle" and g.get("rectangle") else "corridor"


def fence_polygon(cfg):
    """The geofence polygon for this config: the strip polygon from mission.yaml as it is, or
    (D55, in-flight swaps) the V: +-gcs_half_width_m from the strip's west end to x = gcs_x,
    then straight edges widening to +-edge_half_width_m at x = edge_x (the forest's west
    edge). The forest part is the strip polygon's. Every planner, run-time check and
    checker reads the fence through this one function."""
    g = cfg["geofence"]
    if fence_area(cfg) == "rectangle":
        # T11 (D72, owner): the whole rectangle, apron included (mission/world.py derives it)
        return [tuple(map(float, p)) for p in g["rectangle"]]
    poly = [tuple(map(float, p)) for p in g["polygon"]]
    if corridor_shape(cfg) == "strip":
        return poly
    v = g.get("v", {})
    x_w = min(p[0] for p in poly)                                  # the strip's west end (the apron's rear)
    gx, gw = float(v["gcs_x"]), float(v.get("gcs_half_width_m", 21.0))   # (gcs_x, edge_x: mission/world.py)
    ex, ew = float(v["edge_x"]), float(v.get("edge_half_width_m", 80.0))
    forest = [p for p in poly if p[0] >= ex - 1e-6 and abs(p[1]) > ew + 1e-6]   # the forest's corners
    south = sorted((p for p in forest if p[1] < 0), key=lambda p: p[0])
    north = sorted((p for p in forest if p[1] > 0), key=lambda p: -p[0])
    # counter-clockwise like the strip polygon: west end (south), V south edge, forest, V north edge
    return ([(x_w, -gw), (gx, -gw), (ex, -ew)] + south + north + [(ex, ew), (gx, gw), (x_w, gw)])


def fence_from_config(cfg):
    """The mission's geofence (T7r2: the D48 c corridor polygon). A config with the old box
    keys (x_min ...) still gives the box (the T6 regression tests use one)."""
    if "polygon" in cfg["geofence"]:
        return CorridorFence.from_config(cfg)
    return Geofence.from_config(cfg)


# ---------------------------------------------------------------------------
# Separation hold (SPEC 11, D25; task T6a)
# ---------------------------------------------------------------------------
def separation_conflict(target, others, r_safe, hold_extra_m, parked_min_m, airborne_above_m,
                        in_apron_zone, current=None):
    """Would sending `target` (x, y, z) bring this drone too close to a drone it knows of?

    others: {name: (x, y, z)}, positions from the agent's OWN neighbour table (D21,
    dead-reckoned), never from fleet.py. in_apron_zone(x, y, z) -> bool (the plan's).
    Limits:
      * a drone parked on a pad (not airborne): parked_min_m (D25: 5.5 m);
      * an airborne drone, both in the apron zone: R_SAFE (D25: airborne pairs keep R_SAFE);
      * an airborne drone otherwise: R_SAFE + hold_extra_m.
    current: our own position now. A target that does not bring us CLOSER to a drone is
    never a conflict (holding still or moving away is always allowed; without this two
    drones that are already a little too close would each wait for the other).
    Returns (name, distance, limit) of the worst conflict, or None."""
    import math
    worst = None
    tx, ty, tz = target
    t_apron = in_apron_zone(tx, ty, tz)
    for name, (x, y, z) in others.items():
        d = math.dist(target, (x, y, z))
        if current is not None and d >= math.dist(current, (x, y, z)) - 1e-6:
            continue
        if z <= airborne_above_m:
            limit = parked_min_m
        elif t_apron and in_apron_zone(x, y, z):
            limit = r_safe
        else:
            limit = r_safe + hold_extra_m
        if d < limit and (worst is None or d - limit < worst[1] - worst[2]):
            worst = (name, d, limit)
    return worst



# ---------------------------------------------------------------------------
# Braking-distance hold (D28 b; task T6c)
# ---------------------------------------------------------------------------
def closest_approach(rel_pos, rel_vel, horizon_s):
    """Smallest distance over the next horizon_s between two drones that keep today's
    velocities: rel_pos = other - own, rel_vel = other's velocity - own velocity."""
    w2 = sum(c * c for c in rel_vel)
    t = 0.0 if w2 < 1e-9 else max(0.0, min(horizon_s, -sum(p * w for p, w in zip(rel_pos, rel_vel)) / w2))
    return math.sqrt(sum((p + w * t) ** 2 for p, w in zip(rel_pos, rel_vel)))


def _point_segment_dist(p, a, b):
    """Distance from point p to the segment a-b (3D)."""
    ab = [y - x for x, y in zip(a, b)]
    L2 = sum(c * c for c in ab)
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, sum((pp - x) * c for pp, x, c in zip(p, a, ab)) / L2))
    return math.dist(p, [x + c * t for x, c in zip(a, ab)])


def braking_conflict(own_pos, own_vel, intent_vel, others, r_safe, accel_mps2, hold_margin_m, parked_min_m,
                     airborne_above_m, in_apron_zone, extra_m=0.0, reaction_s=0.0, cpa_horizon_s=None,
                     cpa_margin_m=2.0, own_closing_only=False, ahead_vel=None, leg_end=None, still_mps=0.5):
    """Must this drone brake now? (the last line of defence; following acts earlier).

    own_pos, own_vel: from our own telemetry. intent_vel: the velocity we are about to
    command (so a drone at rest that is about to move toward another is caught too).
    others: {name: (x, y, z, vx, vy, vz)} from OUR neighbour table (D21, dead-reckoned),
    never from fleet.py.
    Only a drone we are moving TOWARD can be a conflict (holding still or moving away is
    always allowed, and braking could not help with a drone coming up behind us). For it:
      closing = how fast the distance shrinks: our speed toward it minus its speed away
                from us (dead-reckoned velocity), at least 0,
      limit   = base + closing x reaction_s + closing^2 / (2 accel_mps2) + extra_m,
                (T6g, D31 e: reaction_s, 0.5 s, is how long the real drone flies on before it
                really starts to brake: heartbeat age, our control step, the autopilot's
                lag. T6e: a hold fired correctly without it and still stopped 0.7 m inside
                R_SAFE. own_vel is the drone's REAL velocity, so a drone that overshoots
                our command is checked at its real speed.)
      base    = R_SAFE + hold_margin_m; R_SAFE if both are in the apron zone (D25);
                parked_min_m (no braking term) for a drone parked on a pad.
    extra_m: 0 to start a hold, the hysteresis to end one (same check both ways).
    cpa_horizon_s (T9 Review 1 item 2, option b; None = off, as before): a planned crossing
    (a rider at 45 m passing a relay climbing out ~38 m away) is inside the braking-distance
    limit while never coming near R_SAFE, and the hold then broke the plan. With it, the
    braking-distance part of the limit is waived for an airborne drone if, keeping both
    drones' current velocities (ours: the real one and the one we are about to command, the
    worse), the closest approach over the next cpa_horizon_s stays >= R_SAFE + cpa_margin_m.
    The close-range floor (base + closing x reaction_s) always applies, and the check runs
    again every control step, so a drone that turns toward us is caught as before.
    own_closing_only (T9 decision T9-17): the closing speed is only OUR speed toward the other
    drone (its own motion is its own hold's business). For a relay climbing straight out of the
    chain: holding still cannot help against a drone flying toward it, and a hold there kept it
    low, still counted as a 5th relay (Review 1 dry run 2).
    ahead_vel (T9 decision T9-56; None = off, as before): our velocity one reaction time ahead
    at our measured acceleration. It is a third candidate for "our speed toward it" (the worst
    of the three counts), so a drone speeding up toward another brakes for the speed it will
    have when the brake really starts, not the speed it has now.
    leg_end (T9-181; None = off, as before): the END of the straight move we are on (a vertical
    climb or descent over a pad). A drone that is heard STILL (slower than still_mps: hovering
    over a pad, waiting at a gate) is no conflict if the rest of our move - from here to leg_end,
    plus our own braking distance beyond it (the overshoot) - never comes within base of it.
    The braking-distance term is for a drone we may RUN INTO; we stop at leg_end first. b028
    (7 of 12 runs): a spare climbing to 45 m held 1 m short of it, 29.5 m from a lander hovering
    at 74 m over the next pad (limit at the commanded 5 m/s: 35 m); the lander waited for the
    climber to leave, each waited for the other for 2,400 s.
    Returns (name, distance, limit) of the worst conflict, or None."""
    worst = None
    me_apron = in_apron_zone(*own_pos)
    seg = None
    if leg_end is not None:
        sp = math.sqrt(sum(v * v for v in own_vel))
        dl = [e - p for e, p in zip(leg_end, own_pos)]
        ln = math.sqrt(sum(c * c for c in dl))
        over = sp * sp / (2.0 * accel_mps2)
        if ln > 1e-6:
            u = [c / ln for c in dl]
            seg = (tuple(own_pos), tuple(e + c * over for e, c in zip(leg_end, u)))
        else:
            seg = (tuple(own_pos), tuple(own_pos))
    for name, (x, y, z, vx, vy, vz) in others.items():
        dvec = (x - own_pos[0], y - own_pos[1], z - own_pos[2])
        d = math.sqrt(sum(c * c for c in dvec))
        if d < 1e-6:
            continue
        unit = [c / d for c in dvec]
        toward = max(sum(u * v for u, v in zip(unit, own_vel)), sum(u * v for u, v in zip(unit, intent_vel)))
        if ahead_vel is not None:
            toward = max(toward, sum(u * v for u, v in zip(unit, ahead_vel)))
        if toward <= 0.05:
            continue
        if z <= airborne_above_m:
            limit = parked_min_m + extra_m
        else:
            closing = toward if own_closing_only else max(0.0, toward - sum(u * v for u, v in zip(unit, (vx, vy, vz))))
            base = r_safe if (me_apron and in_apron_zone(x, y, z)) else r_safe + hold_margin_m
            if seg is not None and math.sqrt(vx * vx + vy * vy + vz * vz) < still_mps and \
                    _point_segment_dist((x, y, z), seg[0], seg[1]) >= base:
                continue
            limit = base + closing * reaction_s + closing * closing / (2.0 * accel_mps2) + extra_m
            floor = base + closing * reaction_s + extra_m
            if cpa_horizon_s and floor <= d < limit:
                rel_v = [ov - mv for ov, mv in zip((vx, vy, vz), own_vel)]
                rel_i = [ov - mv for ov, mv in zip((vx, vy, vz), intent_vel)]
                cpa = min(closest_approach(dvec, rel_v, cpa_horizon_s), closest_approach(dvec, rel_i, cpa_horizon_s))
                if cpa >= r_safe + cpa_margin_m + extra_m:
                    continue
        if d < limit and (worst is None or d - limit < worst[1] - worst[2]):
            worst = (name, d, limit)
    return worst
