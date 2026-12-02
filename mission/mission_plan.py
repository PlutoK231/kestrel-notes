"""
mission_plan.py - the whole mission's plan, computed ONCE at start (task T6a; SPEC 4, 6).

Pure functions (no simulator), unit-tested in mission/tests/test_t6a_plan.py.

  * plan_mission()     planner-driven formation: how many surveyors and relays, every slot,
                       which drone (pad) takes which role, the launch groups, the launch
                       corridors, the return "spine" and queue, and the mission time limit.
  * group_pads()       launch groups: pads at least parallel_pad_sep_m apart (D25: 4 pads,
                       24 m) take off / land together.
  * expected_timeline() the planner's own estimate of every drone's take-off and landing
                       time; the mission time limit is the latest end of the sweep that
                       keeps EVERY sortie within plan_fraction x T_MAX_BATTERY.

Launch (D22): relays nearest the GCS first, then surveyors west to east. Roles are given to
pads so that consecutive roles share a launch group whenever pads allow it.

Return (recall, D25): every airborne drone climbs to the return layer where it is, then flies
along the "spine" (the line of surveyors at the stop y, then the relay chain toward the GCS)
to its own queue point. Queue points lie on the spine at queue_first_m, +queue_spacing_m,
... from the GCS (east of the apron, at 70 m). Drones keep their order along the spine, so
nobody overtakes or passes a queued drone. Landing goes from the head of the queue: fly
at 70 m to above the own pad (nobody is ahead), fast descent, LAND; the queue moves up.
"""

import math
from dataclasses import dataclass, field

from mission.planner import PlanError, footprint, pass_time, plan_lanes, relay_count, relay_points, move_time

GCS_NAME = "GCS"


# ---------------------------------------------------------------------------
# Launch groups
# ---------------------------------------------------------------------------
def group_pads(pads, min_sep_m, max_group):
    """Split pads {name: (x, y)} into groups whose pads are pairwise >= min_sep_m apart.
    Greedy, pads sorted by (y, x): each group starts with the lowest free pad and takes
    the next free pads that are far enough from every pad already in it. Returns a list
    of lists of names (every name exactly once)."""
    order = sorted(pads, key=lambda n: (pads[n][1], pads[n][0], n))
    free = list(order)
    groups = []
    while free:
        g = [free.pop(0)]
        # T12-11: partners from the opposite side of the pad field (y) first, so that
        # they fly out on opposite tracks (track_y: by the pad's side). Wide pad field (Dev 3's
        # wide45): partners at y -48 and -24 took the same track, each was "ahead" on the other's
        # path and neither moved. On the shipped 24 pads this gives the same D51 pairs.
        side = (pads[g[0]][1] >= 0)
        for n in sorted(free, key=lambda n: (pads[n][1] >= 0) == side):     # (stable: opposite side first)
            if len(g) >= max_group:
                break
            if all(math.dist(pads[n], pads[m]) >= min_sep_m - 1e-9 for m in g):
                g.append(n)
                free.remove(n)
        groups.append(g)
    # Pairs first, then singles: pairs save the most time early in the launch.
    groups.sort(key=lambda g: -len(g))
    return groups


# ---------------------------------------------------------------------------
# The spine (return path) and queue points
# ---------------------------------------------------------------------------
def spine_points(gcs_xy, x_near, x_far, y_stop):
    """The return path as a polyline from the GCS: GCS -> (x_near, y_stop) -> (x_far, y_stop)."""
    pts = [tuple(gcs_xy), (x_near, y_stop)]
    if x_far > x_near + 1e-6:
        pts.append((x_far, y_stop))
    return pts


def spine_length(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def spine_point(pts, s):
    """(x, y) at arc length s from the GCS along the spine (clamped to its ends)."""
    s = max(0.0, s)
    for a, b in zip(pts, pts[1:]):
        L = math.dist(a, b)
        if s <= L or b == pts[-1]:
            f = min(1.0, s / L) if L > 0 else 0.0
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
        s -= L
    return pts[-1]


def spine_arc(pts, xy):
    """Arc length of the point of the spine nearest to xy."""
    best, s0 = (math.inf, 0.0), 0.0
    for a, b in zip(pts, pts[1:]):
        L = math.dist(a, b)
        if L == 0:
            continue
        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        f = max(0.0, min(L, (xy[0] - a[0]) * ux + (xy[1] - a[1]) * uy))
        d = math.dist(xy, (a[0] + f * ux, a[1] + f * uy))
        if d < best[0]:
            best = (d, s0 + f)
        s0 += L
    return best[1]


def spine_route_points(pts, s_from, s_to):
    """Corner points to fly from arc s_from to arc s_to (s_to < s_from: toward the GCS)."""
    out = [spine_point(pts, s_from)]
    acc = 0.0
    corners = []
    for p in pts[1:-1]:
        acc += math.dist(pts[len(corners)], p)
        corners.append((acc, p))
    for s, p in sorted(corners, reverse=True):
        if s_to < s < s_from:
            out.append(p)
    out.append(spine_point(pts, s_to))
    return out


# ---------------------------------------------------------------------------
# The plan
# ---------------------------------------------------------------------------
@dataclass
class MissionPlan:
    """Everything every agent may know from the start (SPEC 5 'the plan')."""
    gcs_xyz: tuple
    alt: float
    out_alt: float
    back_alt: float
    y_turn: float
    roles: dict                    # name -> ("relay", k-1) or ("surveyor", lane index)
    lane_x: dict                   # lane index -> x
    n_relays: int
    pads: dict                     # name -> (x, y)
    chain: list                    # far end of the line ... relays ... GCS (radio routing)
    launch_groups: list            # [[names]] in launch order
    launch_order: list             # names, relays nearest-first then surveyors west-east
    spine_order: list              # names in order along the spine from the GCS
    corridor_y: dict               # name -> y of its outbound corridor (+-launch_corridor_y_m)
    route_args: tuple              # (passes, speed, accel, smoothing) for sweep.line_route
    queue_first_m: float
    queue_spacing_m: float
    land_from_m: float
    descent_mps: float
    apron_box: tuple               # (xmin, xmax, ymin, ymax) of the apron zone (pads + margin)
    apron_top_m: float             # the apron zone ends at this height (D25)
    sweep_end_after_first_takeoff_s: float   # mission time limit (b), from the timeline
    roi_count: int
    hold_offset_x: float = 0.0     # (kept for the T5 code paths)
    apron_clear_m: float = 25.0
    info: dict = field(default_factory=dict)
    # ----- T7r2 (D46-D51) ---------------------------------------------------------------
    relay_geo: object = None       # mission.chain.Chain: the in-fence relay path and placement
    fence: object = None           # mission.safety.CorridorFence (D48 c)
    spares: list = field(default_factory=list)    # failure spare(s), parked on column 3/4 pads
    spawn_pads: dict = field(default_factory=dict)   # name -> pad the kit spawned it on
    home_pads: dict = field(default_factory=dict)    # name -> pad it lands on (D51 re-homing)
    trickle_order: list = field(default_factory=list)   # landing order (east end first, relays last)
    track_m: float = 12.0          # transit tracks y = +-track_m at 45 m in the corridor
    gate_x: float = -326.0         # coming home, drones leave the chain path here for their pad
    pad_sep_m: float = 24.0        # D51: pads used at the same time are at least this far apart
    relay_keys: dict = field(default_factory=dict)   # name -> relay key (order along the chain)
    sorties: dict = field(default_factory=dict)      # the sortie timeline (plan_sorties)

    def pad_for(self, name, sortie):
        """The pad a drone takes off from in sortie k (sortie 1: where the kit spawned it;
        later: its D51 home pad)."""
        if sortie <= 1 or name not in self.home_pads:
            return self.spawn_pads.get(name, self.pads.get(name))
        return self.home_pads[name]

    def launch_groups_for(self, sortie):
        return self.sorties["groups"][1 if sortie <= 1 else 2]

    # --- names ---
    def name_of(self, role, index):
        for n, r in self.roles.items():
            if r == (role, index):
                return n
        return None

    @property
    def westmost(self):
        return self.name_of("surveyor", 0)

    @property
    def x_near(self):
        return self.lane_x[0]

    @property
    def x_far(self):
        return self.lane_x[max(self.lane_x)]

    def rest_point(self, name):
        role, i = self.roles[name]
        if role == "surveyor":
            return self.lane_x[i], 0.0
        x, y, _z = relay_points(self.gcs_xyz, (self.x_near, 0.0), self.n_relays, self.alt)[i]
        return x, y

    # --- return path ---
    def spine(self, y_stop):
        return spine_points(self.gcs_xyz[:2], self.x_near, self.x_far, y_stop)

    def queue_arc(self, j):
        return self.queue_first_m + j * self.queue_spacing_m

    def in_apron_zone(self, x, y, z):
        x0, x1, y0, y1 = self.apron_box
        return x0 <= x <= x1 and y0 <= y <= y1 and z < self.apron_top_m


def roles_for_pads(groups, role_order):
    """Give roles (in launch order) to the pads group by group. Returns {name: role}."""
    names = [n for g in groups for n in g]
    if len(names) < len(role_order):
        raise ValueError(f"{len(names)} drones in the manifest, the plan needs {len(role_order)}")
    return dict(zip(names, role_order))


def plan_lanes_85(cfg, params, ext, alt):
    """The lanes (SPEC 4.2-4.3) with the owner's 85 m rule (T11 Review 1 item 1, 1 Dec): in normal
    flight neighbouring surveyors are at most planner.spacing_margin x R_COMM apart (0.85), and if
    any ONE surveyor is lost the others re-space across the same width within hop_margin x R_COMM
    (0.95); a lane is added until both hold. spacing_margin absent = hop_margin (the old rule)."""
    pcfg = cfg["planner"]
    r = float(params["R_COMM"])
    sm = float(pcfg.get("spacing_margin") or pcfg["hop_margin"])
    hm = float(pcfg["hop_margin"])
    margin = sm
    for _ in range(40):
        lanes = plan_lanes(tuple(ext), alt, cfg["camera_hfov_rad"], pcfg["image_w_px"], pcfg["image_h_px"],
                           pcfg["edge_see_m"], pcfg["strip_overlap_m"], margin,
                           r, params["R_SAFE"], pcfg["safety_extra_m"])
        n = len(lanes.xs)
        if sm >= hm or n < 3 or (lanes.xs[-1] - lanes.xs[0]) / (n - 2) <= hm * r + 1e-9:
            return lanes
        margin = (lanes.xs[-1] - lanes.xs[0]) / n / r - 1e-6     # one lane more
    return lanes


def chain_relays_85(cfg, params, geo, x_end, y_turn):
    """D50's chain count (one relay lost -> every hop <= hop_margin x R_COMM) plus the owner's 85 m
    rule (T11 Review 1 item 1): with all relays up, every hop <= spacing_margin x R_COMM."""
    from mission.chain import relay_count, worst_hop
    pcfg = cfg["planner"]
    r = float(params["R_COMM"])
    n = relay_count(geo, x_end, y_turn, float(pcfg["hop_margin"]) * r)
    sm = float(pcfg.get("spacing_margin") or pcfg["hop_margin"])
    while worst_hop(geo, x_end, y_turn, n)[0] > sm * r + 1e-9:
        n += 1
        if n > 12:
            raise PlanError("more than 12 relays needed")
    return n


def fleet_size(cfg, params, manifest, extent=None):
    """(surveyors, relays, lanes, y_turn) the planner chooses (SPEC 4.2-4.4)."""
    pcfg = cfg["planner"]
    alt = cfg["survey_alt_m"]
    ext = extent or manifest["roi"]["mission_extent_enu"]
    lanes = plan_lanes_85(cfg, params, ext, alt)
    gx, gy, _ = manifest["gcs"]["pose_enu"][:3]
    gcs = (float(gx), float(gy), float(cfg["agents"]["gcs_antenna_m"]))
    n_r = relay_count(gcs, lanes.xs[0], lanes.y_turn, alt, pcfg["hop_margin"], params["R_COMM"])
    return len(lanes.xs), n_r, lanes, gcs


def expected_timeline(plan_like, cfg, launch_groups, roles, lane_x, gcs, pads, n_relays, y_turn, r_safe):
    """The planner's estimate (sim seconds from the first take-off) of each drone's take-off,
    arrival on station, and - given an end-of-sweep time E - its landing. Returns
    (takeoff, on_station, start_t, landing(E) -> {name: t})."""
    m = cfg["mission"]
    v, a, tau = cfg["speed_mps"], cfg["accel_mps2"], cfg["fleet"]["route_smoothing_s"]
    up, down = m["climb_mps"], cfg["mission"]["descent_mps"]
    out_alt, back_alt, alt = cfg["transit_out_alt_m"], cfg["transit_back_alt_m"], cfg["survey_alt_m"]
    yc = m["launch_corridor_y_m"]

    def leg(d):
        return move_time(d, v, a) + tau if d > 0.01 else 0.0

    def out_leg(d):
        """T6h (D32): launch legs speed up at start_accel_mps2 (gentle start)."""
        if m.get("start_accel_mps2"):
            return start_stop_time(d, v, m["start_accel_mps2"], a, tau)
        return leg(d)

    # T6g (D31 a): the flight from the queue to the pad is slow and gentle in the calm landing.
    qv, qa = (m["queue_speed_mps"], m["queue_accel_mps2"]) if m.get("calm_landing") else (v, a)

    def pad_leg(d):
        return move_time(d, qv, qa) + tau if d > 0.01 else 0.0

    takeoff, on_station = {}, {}
    t = 0.0
    for g in launch_groups:
        for n in g:
            takeoff[n] = t
            px, py = pads[n]
            rx, ry = _rest(roles[n], lane_x, gcs, n_relays, alt)
            side = yc if py >= 0 else -yc
            fly = out_leg(abs(side - py)) + out_leg(abs(rx - px)) + out_leg(abs(side - ry))
            on_station[n] = t + out_alt / up + m["takeoff_overhead_s"] + fly + (out_alt - alt) / down + m["settle_s"]
        # next group: once this one is at transit height and apron_clear_m away
        t += out_alt / up + m["takeoff_overhead_s"] + leg(cfg["agents"]["apron_clear_m"]) * 0.7
    start_t = max(on_station.values()) + 2.0 + m["command_lag_s"]
    pass_s = pass_time(y_turn, v, a) + tau
    spine = spine_points(gcs[:2], lane_x[0], lane_x[max(lane_x)], y_turn)
    order = [n for n in sorted(roles, key=lambda n: spine_arc(spine, _rest(roles[n], lane_x, gcs, n_relays, alt)))]

    if m.get("recall_mode", "queue") == "trickle":
        return takeoff, on_station, start_t, lambda end_t: trickle_landing(
            end_t, cfg, list(reversed(order)), roles, lane_x, gcs, pads, n_relays, y_turn, pass_s, r_safe)

    def landing(end_t):
        # stop at the next turn (worst: a whole pass), climb, fly along the spine
        t_home = end_t + pass_s + m["command_lag_s"] + (back_alt - alt) / up + m["settle_s"]
        far = max(spine_arc(spine, (lane_x[i], y_turn)) for i in lane_x)
        t_queue = t_home + leg(far - m["queue_first_m"] - (len(order) - 1) * m["queue_spacing_m"]) + leg(0) + 2 * tau
        out, t_land = {}, t_queue
        for j, n in enumerate(order):
            px, py = pads[n]
            qx, qy = spine_point(spine, m["queue_first_m"])     # the queue moves up
            each = (pad_leg(math.dist((qx, qy), (px, py))) + (back_alt - m["land_from_m"]) / down + m["land_s"])
            out[n] = t_land + each
            t_land += m["land_cycle_s"]
        return out
    return takeoff, on_station, start_t, landing


def start_stop_time(d, v, a_up, a_down, tau=0.0):
    """T6h: a straight move from rest to rest, speeding up at a_up and slowing down at
    a_down (trapezoid, or triangle when too short to reach v), plus the smoothing tau."""
    d = abs(d)
    if d < 0.01:
        return 0.0
    ramp = v * v / (2 * a_up) + v * v / (2 * a_down)
    if d >= ramp:
        return (d - ramp) / v + v / a_up + v / a_down + tau
    w = math.sqrt(d / (1 / (2 * a_up) + 1 / (2 * a_down)))
    return w / a_up + w / a_down + tau


def start_stop_distance(t, d, v, a_up, a_down):
    """T6h (D34): how far a start_stop_time() move of length d has gone t seconds after it
    started (the same trapezoid; the smoothing tau is left out, so slightly early)."""
    if t <= 0 or d <= 0:
        return 0.0
    ramp = v * v / (2 * a_up) + v * v / (2 * a_down)
    if d < ramp:
        v = math.sqrt(d / (1 / (2 * a_up) + 1 / (2 * a_down)))
    t1, t3 = v / a_up, v / a_down
    d1, d3 = v * t1 / 2, v * t3 / 2
    t2 = max(0.0, (d - d1 - d3) / v)
    if t <= t1:
        return 0.5 * a_up * t * t
    if t <= t1 + t2:
        return d1 + v * (t - t1)
    tt = min(t - t1 - t2, t3)
    return min(d, d1 + v * t2 + v * tt - 0.5 * a_down * tt * tt)


def point_along(points, s):
    """The point s metres along the polyline `points`."""
    for p, q in zip(points, points[1:]):
        seg = math.dist(p, q)
        if s <= seg and seg > 0:
            f = s / seg
            return (p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1]))
        s -= seg
    return points[-1]


def route_after(points, s):
    """T6j round 2: the part of the polyline `points` still ahead after s metres: the point
    s metres along, then every corner after it."""
    out = [point_along(points, s)]
    done = 0.0
    for p, q in zip(points, points[1:]):
        done += math.dist(p, q)
        if done > s:
            out.append(q)
    return out


def route_distance(points, xy):
    """T6j round 2: the smallest sideways distance (m) from xy to the polyline `points`
    (one point = just that point)."""
    if len(points) == 1:
        return math.dist(points[0], xy)
    best = float("inf")
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        f = 0.0 if L2 == 0 else max(0.0, min(1.0, ((xy[0] - ax) * dx + (xy[1] - ay) * dy) / L2))
        best = min(best, math.hypot(ax + f * dx - xy[0], ay + f * dy - xy[1]))
    return best


def trickle_landing(end_t, cfg, order, roles, lane_x, gcs, pads, n_relays, y_turn, pass_s, r_safe,
                    pos_fn=None, route_fn=None, pad_sep_m=None, trace=None, gate_wait=False, arc_fn=None):
    """T6h (D32): the planner's model of the trickle recall, with the GCS's own rules
    (mission/agents/ground.py trickle_block). Returns {name: landing time}.
      * the line finishes its pass (worst case a whole pass) and everyone waits at its
        working position; RECALL and each GO HOME take command_lag_s to arrive;
      * GO HOME in `order` (far east first, relays last); the next one goes recall_gap_s
        after the previous drone left, and not while a drone whose pad is closer than
        recall_pad_sep_m to ours is descending (from its descent start to its landing);
      * D34 (a): and only once the previous drone is recall_clear_rsafe x R_SAFE (40 m)
        away sideways from our working position (its modelled route, heard command_lag_s
        later), or has landed;
      * T6j round 2: and only once no drone sent home earlier (and not landed) still has
        recall_route_clear_rsafe x R_SAFE (40 m) or less of route left near our working
        position (its modelled route, heard command_lag_s later);
      * the trip: climb to recall_alt_m at climb_mps, fly straight to above the pad (speeding
        up at start_accel_mps2, slowing down at 0.8 x accel_mps2 like mission/path.py), descend
        at recall_descent_mps (recall_descent_accel_mps2 up, 0.8 x that down), then LAND.
    The line may stop at either turn (y = +y_turn or -y_turn): the worse of the two counts.
    T7r2: pos_fn(name, y_stop) -> (x, y) working position, route_fn(name, pos, y_stop) -> the
    corner points of the trip home after pos (the in-fence route); pad_sep_m: D51 (descents on
    pads closer than this do not overlap); gate_wait: True = a drone whose pad is busy waits at
    its pad gate (the next GO HOME is not held back), False = GO HOME waits (T6h). None = the T6
    behaviour."""
    m = cfg["mission"]
    v, a, tau = cfg["speed_mps"], cfg["accel_mps2"], cfg["fleet"]["route_smoothing_s"]
    alt, r_alt = cfg["survey_alt_m"], m["recall_alt_m"]
    lag, gap, sep = m["command_lag_s"], m["recall_gap_s"], m["recall_pad_sep_m"]
    if pad_sep_m is not None:
        sep = pad_sep_m
    qa = m["recall_descent_accel_mps2"]
    dv = m["recall_descent_mps"]
    if m.get("land_stack"):                                   # T12-18
        qa, dv = m.get("stack_descent_accel_mps2", qa), m.get("stack_descent_mps", dv)
    climb = (r_alt - alt) / m.get("recall_climb_mps", m["climb_mps"]) + m["settle_s"]
    offset = bool(m.get("recall_offset")) and route_fn is not None      # T12-3
    wait_alt = r_alt - (r_safe + float(m.get("launch_stack_margin_m", 4.0)))
    up_r = m.get("recall_climb_mps", m["climb_mps"])
    climb1 = max(0.0, wait_alt - alt) / up_r                  # at RECALL, every surveyor
    climb2 = (r_alt - max(wait_alt, alt)) / up_r + m["settle_s"]   # after its GO HOME
    ahead = float(m.get("recall_merge_ahead_m", 10.0))
    ogap = float(m.get("recall_offset_gap_s", 2.0))
    desc = start_stop_time(r_alt - m["land_from_m"], dv, qa, 0.8 * qa) + m["settle_s"]
    need_l = r_safe + float(m.get("launch_stack_margin_m", 4.0))     # T12-4: the last part of a stacked
    tail = start_stop_time(max(0.0, need_l - m["land_from_m"]), dv, qa, 0.8 * qa) + \
        m["settle_s"] + m["land_s"]                                   # descent, after the one below landed
    # T12-5 (recall_at_turn): the GCS recalls one turn early, so the line is at rest at a turn
    # by end_t; T6h: the line finishes its pass after end_t (worst case a whole pass)
    t_ready = end_t + (0.0 if m.get("recall_at_turn") else pass_s) + lag + m["settle_s"]
    clear = m.get("recall_clear_rsafe", 0) * r_safe
    rclear = m.get("recall_route_clear_rsafe", 0) * r_safe     # T6j round 2
    v = m.get("recall_speed_mps") or v                         # T6j round 2: trip home speed (T12-12: 14)
    worst = {}
    for y_stop in (y_turn, -y_turn):
        out, desc_window, g_prev, prev, earlier = {}, [], None, None, []
        for n in order:
            kind, i = roles[n]
            if pos_fn is not None:
                pos = tuple(pos_fn(n, y_stop))
            elif kind == "surveyor":
                pos = (lane_x[i], y_stop)
            else:
                pos = relay_points(gcs, (lane_x[0], y_stop), n_relays, alt)[i][:2]
            pre = offset and kind == "surveyor"           # T12-3: climbed at RECALL, merges abeam
            g = t_ready if g_prev is None else g_prev + lag + (ogap if offset else gap)
            why = [("gap", g)]
            t_ab = -math.inf
            if offset and prev is not None:               # T12-3: the drone merges once prev is level
                p_pts, p_dep, p_len, p_land = prev
                t = max(g, p_dep)
                my_arc = arc_fn(pos, y_stop) if (arc_fn is not None and not pre) else None
                while t < p_land:
                    here = point_along(p_pts, start_stop_distance(max(0.0, t - p_dep), p_len, v,
                                                                  m["start_accel_mps2"], 0.8 * a))
                    if (here[0] <= pos[0] + ahead) if my_arc is None else (arc_fn(here, y_stop) <= my_arc + ahead):
                        break
                    t += 0.5
                t_ab = min(t, p_land) + lag
                why.append(("abeam", t_ab))
            if prev is not None and clear > 0 and not offset:         # D34 (a): previous 40 m clear
                p_pts, p_dep, p_len, p_land = prev
                t = g - lag
                while t < p_land:
                    here = point_along(p_pts, start_stop_distance(t - p_dep, p_len, v, m["start_accel_mps2"], 0.8 * a))
                    if math.dist(here, pos) >= clear:
                        break
                    t += 0.5
                g = max(g, min(t, p_land) + lag)
                why.append(("clear40", g))
            rc_n = need_l if offset else rclear            # T12-3: earlier routes need_l clear
            if rc_n > 0:                                   # T6j round 2: earlier routes clear
                t = g - lag

                def blocked(t):
                    for p_pts, p_dep, p_len, p_land in earlier:
                        if t < p_land:
                            s_now = start_stop_distance(max(0.0, t - p_dep), p_len, v,
                                                        m["start_accel_mps2"], 0.8 * a)
                            if route_distance(route_after(p_pts, s_now), pos) < rc_n:
                                return True
                    return False
                while blocked(t):
                    t += 0.5
                g = max(g, t + lag)
                why.append(("route40", g))
            moved = True
            while moved and not gate_wait:     # wait while a nearby pad is in use (descent)
                moved = False
                for pad_m, d0, d1 in desc_window:
                    if math.dist(pads[n], pad_m) < sep - 1e-9 and d0 <= g < d1:
                        g, moved = d1, True
            if route_fn is not None:
                pts = [pos] + [tuple(q) for q in route_fn(n, pos, y_stop)]
            elif m.get("recall_route", "straight") == "spine" and kind == "surveyor" and pos[0] > lane_x[0] + 1.0:
                pts = [pos, (lane_x[0], y_stop), tuple(pads[n])]
            else:
                pts = [pos, tuple(pads[n])]
            dist = sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))
            leg = start_stop_time(dist, v, m["start_accel_mps2"], 0.8 * a, tau)
            if pre:
                dep = max(g + lag + climb2, t_ready + climb1 + climb2, t_ab)
            elif offset:
                dep = max(g + lag, t_ab) + climb        # T12-3: a relay climbs once its turn comes
            else:
                dep = g + lag + climb
            d0 = dep + leg
            if m.get("land_stack"):
                # T12-4: stacked landings: we come down right behind a drone landing on a pad of our
                # block, need above it, and finish once it has landed; and (T12-18, measured) at most
                # one landing every stack_land_interval_s at the GCS
                land_t = d0 + desc + m["land_s"]
                if desc_window:
                    land_t = max(land_t, max(w1 for _p, _w0, w1 in desc_window) + float(m.get("stack_land_interval_s", 0.0)))
                for pad_m, w0, w1 in desc_window:
                    if math.dist(pads[n], pad_m) < sep - 1e-9 and w1 > d0:
                        land_t = max(land_t, w1 + tail)
                out[n] = land_t
            else:
                moved = gate_wait
                while moved:                       # T7r2 (D51): the drone waits at its pad gate
                    moved = False
                    for pad_m, w0, w1 in desc_window:
                        if math.dist(pads[n], pad_m) < sep - 1e-9 and d0 < w1 and d0 + desc + m["land_s"] > w0:
                            d0, moved = w1, True
                out[n] = d0 + desc + m["land_s"]
            desc_window.append((pads[n], d0, out[n]))
            why.append(("pad", g))
            if trace is not None:
                trace.append((y_stop, n, [(k, round(v, 1)) for k, v in why], round(leg, 1), round(out[n], 1)))
            g_prev, prev = g, (pts, dep, dist, out[n])
            earlier.append(prev)
        for n, t in out.items():
            worst[n] = max(worst.get(n, 0.0), t)
    return worst


def _rest(role, lane_x, gcs, n_relays, alt):
    kind, i = role
    if kind == "surveyor":
        return lane_x[i], 0.0
    x, y, _ = relay_points(gcs, (lane_x[0], 0.0), n_relays, alt)[i]
    return x, y


def sweep_end_limit(cfg, params, takeoff, landing):
    """The latest end-of-sweep time (from the first take-off) keeping every sortie
    (take-off to touch-down) within plan_fraction x T_MAX_BATTERY, minus end_margin_s."""
    cap = cfg["mission"]["plan_fraction"] * params["T_MAX_BATTERY"] * 60.0
    lo, hi = 0.0, cap
    for _ in range(60):
        mid = (lo + hi) / 2
        land = landing(mid)
        if max(land[n] - takeoff[n] for n in land) <= cap:
            lo = mid
        else:
            hi = mid
    return lo - cfg["mission"]["end_margin_s"], cap


def plan_mission_t6(cfg, params, manifest, extent=None):
    """T6 PLAN (kept unchanged for the T6 tests and for comparison; the mission uses
    plan_mission below since T7r2). The full plan (see module docstring). extent: override of the search area (our config
    only, for small test flights); None = the manifest's."""
    m, acfg = cfg["mission"], cfg["agents"]
    n_s, n_r, lanes, gcs = fleet_size(cfg, params, manifest, extent)
    names = [v["name"] for v in manifest["vehicles"]]
    if len(names) < n_s + n_r:
        raise ValueError(f"the plan needs {n_s + n_r} drones ({n_s} surveyors + {n_r} relays), "
                         f"the manifest has {len(names)}")
    use = names[:n_s + n_r]                  # spares (T7) would be the rest: none spawned here
    pads = {v["name"]: tuple(v["spawn"]["enu"][:2]) for v in manifest["vehicles"] if v["name"] in use}
    groups = group_pads(pads, m["parallel_pad_sep_m"], m["launch_group_max"])
    role_order = [("relay", k) for k in range(n_r)] + [("surveyor", i) for i in range(n_s)]
    roles = roles_for_pads(groups, role_order)
    by_role = {r: n for n, r in roles.items()}
    launch_order = [by_role[r] for r in role_order]
    # Launch groups re-ordered so the group holding the earliest role goes first.
    groups.sort(key=lambda g: min(launch_order.index(n) for n in g))
    lane_x = {i: lanes.xs[i] for i in range(n_s)}
    yc = m["launch_corridor_y_m"]
    corridor = {}
    for g in groups:
        if len(g) == 1:
            corridor[g[0]] = yc if pads[g[0]][1] >= 0 else -yc
        else:
            lo_n = min(g, key=lambda n: pads[n][1])
            for n in g:
                corridor[n] = -yc if n == lo_n else yc
    chain = [by_role[("surveyor", i)] for i in reversed(range(n_s))] + \
            [by_role[("relay", k)] for k in reversed(range(n_r))] + [GCS_NAME]
    spine_order = [by_role[("relay", k)] for k in range(n_r)] + [by_role[("surveyor", i)] for i in range(n_s)]
    v, a, smooth = cfg["speed_mps"], cfg["accel_mps2"], cfg["fleet"]["route_smoothing_s"]
    takeoff, on_station, start_t, landing = expected_timeline(None, cfg, groups, roles, lane_x, gcs, pads,
                                                              n_r, lanes.y_turn, params["R_SAFE"])
    end_t, cap = sweep_end_limit(cfg, params, takeoff, landing)
    pass_s = pass_time(lanes.y_turn, v, a) + smooth
    passes = math.ceil(max(0.0, end_t - start_t) / pass_s) + 4
    px = [p[0] for p in pads.values()]
    py = [p[1] for p in pads.values()]
    mg = m["apron_margin_m"]
    land = landing(end_t)
    plan = MissionPlan(
        gcs_xyz=gcs, alt=cfg["survey_alt_m"], out_alt=cfg["transit_out_alt_m"],
        back_alt=cfg["transit_back_alt_m"], y_turn=lanes.y_turn, roles=roles, lane_x=lane_x,
        n_relays=n_r, pads=pads, chain=chain, launch_groups=groups, launch_order=launch_order,
        spine_order=spine_order, corridor_y=corridor, route_args=(passes, v, a, smooth),
        queue_first_m=m["queue_first_m"], queue_spacing_m=m["queue_spacing_m"],
        land_from_m=m["land_from_m"], descent_mps=m["descent_mps"],
        apron_box=(min(px) - mg, max(px) + mg, min(py) - mg, max(py) + mg), apron_top_m=m["apron_top_m"],
        sweep_end_after_first_takeoff_s=end_t, roi_count=int(manifest["roi"].get("roi_count", 10)),
        apron_clear_m=acfg["apron_clear_m"])
    plan.info = {
        "surveyors": n_s, "relays": n_r, "flying": n_s + n_r,
        "extent": list(extent or manifest["roi"]["mission_extent_enu"]),
        "lanes_x": [round(x, 2) for x in lanes.xs], "spacing_m": round(lanes.spacing, 2),
        "y_turn_m": round(lanes.y_turn, 2), "pass_s": round(pass_s, 2),
        "roles": {n: list(r) for n, r in roles.items()}, "launch_groups": groups,
        "corridor_y": corridor, "chain": chain,
        "sortie_cap_s": cap, "sweep_end_after_first_takeoff_s": round(end_t, 1),
        "expected": {"start_t": round(start_t, 1),
                     "takeoff": {n: round(t, 1) for n, t in takeoff.items()},
                     "on_station": {n: round(t, 1) for n, t in on_station.items()},
                     "landing": {n: round(t, 1) for n, t in land.items()},
                     "sortie_s": {n: round(land[n] - takeoff[n], 1) for n in land}},
    }
    return plan


# ---------------------------------------------------------------------------
# T7r2 (D46-D51): routes inside the corridor geofence
# ---------------------------------------------------------------------------
def out_route(plan, name, pad, slot_xy):
    """The trip out after the climb over the pad (task 2.4, D48 c). [(x, y, z)] corners:
    sideways to the drone's transit track (y = +-track_m) at out_alt, east along the track to
    above its slot's x, straight down to the work height, then sideways to the slot.
    Paired drones (pads >= 24 m apart) use opposite tracks, 2 x track_m = 24 m apart."""
    from mission.pads import track_y
    ty = track_y(pad, getattr(plan, "launch_track_m", None) or plan.track_m)      # (T12-8)
    sx, sy = slot_xy
    return [(pad[0], ty, plan.out_alt), (sx, ty, plan.out_alt), (sx, ty, plan.alt), (sx, sy, plan.alt)]


def _gate_arc(path, gate_x):
    """Arc length along `path` (from the GCS) where it first reaches x = gate_x."""
    acc = 0.0
    for a, b in zip(path, path[1:]):
        L = math.dist(a, b)
        if (a[0] - gate_x) * (b[0] - gate_x) <= 0 and b[0] != a[0]:
            return acc + L * (gate_x - a[0]) / (b[0] - a[0])
        acc += L
    return 0.0


def home_route(plan, name, xy, y_stop, pad):
    """The trip home at recall height (task 2.4) from xy (the drone's working position) to
    above `pad`, as corner points [(x, y)], every piece inside the fence's 5 m margin:
      * a surveyor first flies west along the stopped line to its west end (x_near, y_stop)
        (over the drones still waiting at 20 m: the radio chain stays under it, D33);
      * then back along the relay chain's path toward the GCS (round the corridor exit),
      * leaving it at x = gate_x for its pad's "gate" point (gate_x, gate_y(pad)), and on to
        above the pad. Relays start from where they are on the chain path.
    T12-3 (plan.recall_offset_m > 0): the same way home, but recall_offset_m to the SIDE of the
    stopped line and of the relay path (the side towards y = 0), so it never passes over a drone
    still waiting there: a surveyor joins the line's track diagonally recall_merge_back_m west of
    its own x; a relay joins the path's offset track recall_merge_back_m nearer the GCS than
    itself; both then follow the offset track to the gate."""
    from mission.chain import length, point_at
    from mission.pads import gate_y
    end = (plan.x_near, y_stop)
    path = plan.relay_geo.path(end)
    pts = []
    off = getattr(plan, "recall_offset_m", 0.0) or 0.0
    surveyor = plan.roles.get(name, ("", 0))[0] == "surveyor"
    s_gate = _gate_arc(path, plan.gate_x)
    if off > 0:
        back = getattr(plan, "recall_merge_back_m", 0.0) or 0.0
        side = (0.0, -1.0) if y_stop >= 0 else (0.0, 1.0)
        # the path continued along the line (east), so that its end corner is mitred too: the
        # line's track and the path's track then meet off_m from both
        ext = list(path) + [(plan.x_near + 100.0, y_stop)]
        end_c = _offset_corner(ext, len(path) - 1, off, side)
        # a surveyor already past the line's end corner (on the relay path's track, e.g. after giving
        # way) continues from where it is, like a relay (1 km dry run: its route started again at the
        # line's end, behind it, and it blocked the queue)
        if surveyor and xy[0] > end_c[0] - 1.0:
            if xy[0] > end_c[0] + 1.0:
                pts.append((max(end_c[0], xy[0] - back), end_c[1]))
            pts.append(end_c)
            s_join = length(path)
        else:
            s_from = _project(path, xy)
            s_join = max(s_gate, s_from - back)
            if s_from > s_gate + 1.0:
                pts.append(_offset_point(path, s_join, off, side))
        if s_join > s_gate + 1.0:
            acc, corners = 0.0, []
            for i in range(1, len(path) - 1):
                acc += math.dist(path[i - 1], path[i])
                if s_gate + 0.5 < acc < s_join - 0.5:
                    corners.append(_offset_corner(path, i, off, side))
            pts += list(reversed(corners))
            pts.append(_offset_point(path, s_gate, off, side))
        pts.append((plan.gate_x, gate_y(pad, plan.track_m)))
        pts.append(tuple(pad))
        return pts
    if surveyor and xy[0] > plan.x_near + 1.0:
        pts.append(end)
        s_from = length(path)
    else:
        s_from = _project(path, xy)
    if s_from > s_gate + 1.0:
        acc, corners = 0.0, []
        for a, b in zip(path, path[1:]):
            acc += math.dist(a, b)
            if s_gate + 0.5 < acc < s_from - 0.5:
                corners.append(b)
        pts += list(reversed(corners))
        pts.append(point_at(path, s_gate))
    pts.append((plan.gate_x, gate_y(pad, plan.track_m)))
    pts.append(tuple(pad))
    return pts


def _side_normal(a, b, side):
    """T12-3: unit normal of segment a-b, on the side of the vector `side`."""
    L = math.dist(a, b) or 1.0
    n = (-(b[1] - a[1]) / L, (b[0] - a[0]) / L)
    if n[0] * side[0] + n[1] * side[1] < 0 or (abs(n[0] * side[0] + n[1] * side[1]) < 1e-9 and n[0] < 0):
        n = (-n[0], -n[1])
    return n


def _offset_point(path, s, d, side):
    """T12-3: the point at arc length s along `path`, moved d to the `side` of its segment."""
    from mission.chain import point_at
    acc = 0.0
    seg = (path[0], path[1])
    for a, b in zip(path, path[1:]):
        L = math.dist(a, b)
        seg = (a, b)
        if acc + L >= s:
            break
        acc += L
    p = point_at(path, s)
    n = _side_normal(seg[0], seg[1], side)
    return (p[0] + d * n[0], p[1] + d * n[1])


def _offset_corner(path, i, d, side):
    """T12-3: corner i of `path` moved d to the side of both its segments (mitred, at most 2 d)."""
    n1 = _side_normal(path[i - 1], path[i], side)
    n2 = _side_normal(path[i], path[i + 1], side)
    mx, my = n1[0] + n2[0], n1[1] + n2[1]
    L = math.hypot(mx, my)
    if L < 1e-9:
        mx, my, L = n1[0], n1[1], 1.0
    mx, my = mx / L, my / L
    k = d / max(0.5, mx * n1[0] + my * n1[1])
    return (path[i][0] + k * mx, path[i][1] + k * my)


def _project(path, xy):
    """Arc length of the point of `path` nearest to xy."""
    best, s0 = (math.inf, 0.0), 0.0
    for a, b in zip(path, path[1:]):
        L = math.dist(a, b)
        if L == 0:
            continue
        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        f = max(0.0, min(L, (xy[0] - a[0]) * ux + (xy[1] - a[1]) * uy))
        d = math.dist(xy, (a[0] + f * ux, a[1] + f * uy))
        if d < best[0]:
            best = (d, s0 + f)
        s0 += L
    return best[1]


def working_point(plan, name, y, n_live=None):
    """Where drone `name` works when the line's west end is at y (relays: D50 placement)."""
    kind, i = plan.roles[name]
    if kind == "surveyor":
        return plan.lane_x[i], y
    n = plan.n_relays if n_live is None else n_live
    x, yy, _z = plan.relay_geo.point((plan.x_near, y), i, n)
    return x, yy


# ---------------------------------------------------------------------------
# T7r2 (D49): the sortie timeline
# ---------------------------------------------------------------------------
def launch_model(plan, cfg, groups, pad_of, r_safe=None):
    """The planner's estimate (sim s from the sortie's first take-off) of each drone's take-off
    and arrival on station (on its slot at 20 m) for launch `groups`, flying out_route().
    Returns (takeoff, on_station, start_t)."""
    m = cfg["mission"]
    v, a, tau = cfg["speed_mps"], cfg["accel_mps2"], cfg["fleet"]["route_smoothing_s"]
    ga = m.get("start_accel_mps2") or a
    up, down = m["climb_mps"], m["descent_mps"]
    if m.get("launch_stack") and m.get("transit_speed_mps"):
        v = max(v, float(m["transit_speed_mps"]))          # T12-12: the launch tracks at 14 m/s

    def leg(d):
        return start_stop_time(d, v, ga, a, tau)

    stack = bool(m.get("launch_stack"))
    if stack:
        # T12-2 stacked departures: the autopilot's take-off to takeoff_handoff_m at climb_mps,
        # then our own climb at launch_climb_mps; the next group is granted once this one is
        # R_SAFE + launch_stack_margin_m above its pads (counted straight up: the worst case)
        hand = float(m.get("takeoff_handoff_m", 6.0))
        up2 = float(m.get("launch_climb_mps", up))
        down = float(m.get("launch_descent_mps", down))
        if r_safe is None:
            raise ValueError("launch_model: stacked departures need R_SAFE (params)")
        need = float(r_safe) + float(m.get("launch_stack_margin_m", 4.0))
        climb_s = hand / up + (plan.out_alt - hand) / up2
        gap_s = m["takeoff_overhead_s"] + hand / up + max(0.0, need - hand) / up2 + m["command_lag_s"]
    else:
        climb_s = plan.out_alt / up
        gap_s = plan.out_alt / up + m["takeoff_overhead_s"] + leg(cfg["agents"]["apron_clear_m"]) * 0.7
    takeoff, on_station, t = {}, {}, 0.0
    for g in groups:
        for n in g:
            takeoff[n] = t
            pad = pad_of(n)
            pts = out_route(plan, n, pad, working_point(plan, n, 0.0))
            fly = leg(abs(pts[0][1] - pad[1])) + leg(math.dist(pts[0][:2], pts[1][:2])) + \
                leg(math.dist(pts[2][:2], pts[3][:2]))
            on_station[n] = (t + m["takeoff_overhead_s"] + climb_s + fly
                             + abs(plan.out_alt - plan.alt) / down + 2 * m["settle_s"])
        t += gap_s
    start_t = max(on_station.values()) + 2.0 + m["command_lag_s"]
    return takeoff, on_station, start_t


def landing_model(plan, cfg, params, order, pad_of, pass_s):
    """landing(end_t) -> {name: landing time}: the trickle recall (D32-D35 rules, T6j) on the
    T7r2 routes (home_route) and the D51 pad rule."""
    def pos_fn(n, y):
        return working_point(plan, n, y)

    def route_fn(n, pos, y):
        return home_route(plan, n, pos, y, pad_of(n))
    def arc_fn(xy, y):
        return _project(plan.relay_geo.path((plan.x_near, y)), xy)
    pads = {n: pad_of(n) for n in order}
    return lambda end_t: trickle_landing(end_t, cfg, order, plan.roles, plan.lane_x, plan.gcs_xyz, pads,
                                         plan.n_relays, plan.y_turn, pass_s, params["R_SAFE"],
                                         pos_fn=pos_fn, route_fn=route_fn, pad_sep_m=plan.pad_sep_m,
                                         gate_wait=True, arc_fn=arc_fn)


def plan_sorties(plan, cfg, params, t_start=0.0):
    """D49: the whole mission's timeline, in sim seconds (our common clock).
      sortie 1  from t_start: launch from the kit's pads, sweep, trickle recall, land on the
                D51 home pads; its sweep ends at the latest time that keeps EVERY drone's
                sortie <= plan_fraction x T_MAX_BATTERY (minus end_margin_s) AND lets every
                drone finish its battery swap (swap_s) before its sortie-2 take-off.
      sortie 2  planned BACKWARDS: the whole line sweeping from sortie2_sweep_from_s (1790 s);
                it sweeps until all markers are reported or its own battery limit.
      The plan is refused (PlanError) if sortie 2 cannot sweep from 1790 s to at least one
      full cycle (2 passes) after the last marker appears (1800 s) within the battery limit.
    Returns a dict (also printed as a table by timeline_table())."""
    m = cfg["mission"]
    v, a, tau = cfg["speed_mps"], cfg["accel_mps2"], cfg["fleet"]["route_smoothing_s"]
    pass_s = pass_time(plan.y_turn, v, a) + tau
    cap = m["plan_fraction"] * params["T_MAX_BATTERY"] * 60.0
    swap = m["swap_s"]
    order = plan.trickle_order
    g1 = plan.launch_groups
    g2 = plan.sorties["groups"][2]
    tk1, os1, st1 = launch_model(plan, cfg, g1, lambda n: plan.pad_for(n, 1), params["R_SAFE"])
    tk2, os2, st2 = launch_model(plan, cfg, g2, lambda n: plan.pad_for(n, 2), params["R_SAFE"])
    land1 = landing_model(plan, cfg, params, order, lambda n: plan.pad_for(n, 2), pass_s)
    land2 = land1                                       # same pads, same order
    end2_rel, _ = sweep_end_limit(cfg, params, tk2, land2)
    cycle = 2 * pass_s
    if m.get("sortie2_align_turn"):
        # T12-6: START so that the first turn comes just after the last marker appears; the sweep is
        # complete at the end of the first whole pass (both turn rows reached after last_marker_s)
        from mission.sweep import LineSchedule
        st = LineSchedule(plan.x_near, plan.y_turn, *plan.route_args).starts
        t0_2 = float(m["last_marker_s"]) - st[1] + float(m.get("sortie2_align_margin_s", 3.0))
        need_until = t0_2 + st[2]
    else:
        t0_2 = float(m["sortie2_sweep_from_s"])
        need_until = float(m["last_marker_s"]) + cycle
    launch2 = t0_2 - st2 - m["sortie2_launch_slack_s"]
    problems = []
    if launch2 + end2_rel < need_until:
        why = ("START + half a pass + one pass" if m.get("sortie2_align_turn")
               else f"last marker {m['last_marker_s']} s + one cycle {cycle:.0f} s")
        problems.append(f"sortie 2 can sweep only until {launch2 + end2_rel:.0f} s, but must sweep until "
                        f"{need_until:.0f} s ({why}) within {cap:.0f} s of battery")
    # Sortie 1: battery, and every swap done before that drone's sortie-2 take-off.
    lo, hi = 0.0, cap
    for _ in range(60):
        mid = (lo + hi) / 2
        L = land1(mid)
        ok = max(L[n] - tk1[n] for n in L) <= cap and \
            all(t_start + L[n] + swap <= launch2 + tk2[n] for n in L)
        lo, hi = (mid, hi) if ok else (lo, mid)
    end1_rel = lo - m["end_margin_s"]
    if end1_rel < st1 + pass_s:
        problems.append(f"sortie 1 has no time to sweep (sweep end {end1_rel:.0f} s after take-off, "
                        f"line formed at {st1:.0f} s)")
    L1, L2 = land1(end1_rel), land2(end2_rel)
    out = {
        "pass_s": round(pass_s, 2), "cycle_s": round(cycle, 2), "cap_s": cap, "swap_s": swap,
        "t_start": round(t_start, 1),
        "s1": {"start_rel": round(st1, 1), "sweep_end_rel": round(end1_rel, 1),
               "takeoff_rel": {n: round(t, 1) for n, t in tk1.items()},
               "on_station_rel": {n: round(t, 1) for n, t in os1.items()},
               "landing_rel": {n: round(t, 1) for n, t in L1.items()},
               "sortie_s": {n: round(L1[n] - tk1[n], 1) for n in L1}},
        "s2": {"launch_abs": round(launch2, 1), "t0_target_abs": t0_2, "start_rel": round(st2, 1),
               "sweep_end_rel_limit": round(end2_rel, 1), "sweep_until_abs_limit": round(launch2 + end2_rel, 1),
               "need_until_abs": round(need_until, 1),
               "takeoff_rel": {n: round(t, 1) for n, t in tk2.items()},
               "on_station_rel": {n: round(t, 1) for n, t in os2.items()},
               "landing_rel_at_limit": {n: round(t, 1) for n, t in L2.items()},
               "sortie_s_at_limit": {n: round(L2[n] - tk2[n], 1) for n in L2}},
        "problems": problems,
        "mode": "two_sortie",
    }
    if problems and m.get("degrade", True):
        # T12-33 (T12 Review 5 item 2): DEGRADE, DON'T REFUSE. Only a sweep of the whole forest after the
        # last marker appears is strictly needed. When the two sorties do not fit (e.g. T_MAX 15, R_COMM
        # 75), fly ONE sortie, from the kit's pads, launched so that the line's START comes when sortie 2's
        # would (first turn just after last_marker_s); it sweeps as long as its battery allows. The
        # timeline says which plan and why, and what is lost when even that does not cover everything.
        end_one, _ = sweep_end_limit(cfg, params, tk1, land1)
        launch_one = t0_2 - st1 - m["sortie2_launch_slack_s"]
        until_one = launch_one + end_one
        covers = until_one >= need_until
        why = "; ".join(problems)
        out.update(mode="one_sortie", degraded_from=problems, problems=[],
                   one={"launch_abs": round(launch_one, 1), "start_rel": round(st1, 1),
                        "sweep_end_rel": round(end_one, 1), "sweep_until_abs": round(until_one, 1),
                        "need_until_abs": round(need_until, 1), "covers": covers,
                        "takeoff_rel": {n: round(t, 1) for n, t in tk1.items()},
                        "landing_rel": {n: round(t, 1) for n, t in land1(end_one).items()}},
                   choice=(f"ONE SORTIE (two do not fit: {why}). Launch at {launch_one:.0f} s, the line sweeping "
                           f"from {launch_one + st1:.0f} s (START aligned to {t0_2:.0f} s) until at most "
                           f"{until_one:.0f} s; the whole forest after {m['last_marker_s']} s needs until "
                           f"{need_until:.0f} s: " + ("covered." if covers else
                           f"NOT covered: the sweep ends {need_until - until_one:.0f} s early, so the part of the "
                           f"forest the line has not reached again after {m['last_marker_s']} s may hide a late marker.")))
    else:
        out["choice"] = "TWO SORTIES (both fit)" if not problems else "two sorties do not fit: " + "; ".join(problems)
    return out


def timeline_table(plan):
    """The timeline as text (task 2.6: printed before the run): each drone's take-off, on
    station, landing and sortie length in sortie 1 and sortie 2 (absolute sim s)."""
    s = plan.sorties["timeline"]
    t1, s1, s2 = s["t_start"], s["s1"], s["s2"]
    head = [f"PLAN: {s.get('choice', '')}"]
    l2 = s2["launch_abs"]
    rows = [f"Timeline (sim s, common clock). Battery cap per sortie {s['cap_s']:.0f} s; swap {s['swap_s']:.0f} s; "
            f"pass {s['pass_s']:.1f} s.",
            f"Sortie 1: first take-off {t1:.0f}, line sweeping from {t1 + s1['start_rel']:.0f}, sweep ends "
            f"{t1 + s1['sweep_end_rel']:.0f}.",
            f"Sortie 2: first take-off {l2:.0f}, line sweeping from {l2 + s2['start_rel']:.0f} (target "
            f"{s2['t0_target_abs']:.0f}), sweep may last until {s2['sweep_until_abs_limit']:.0f} (needed "
            f"{s2['need_until_abs']:.0f}).",
            f"{'drone':<26}{'role':<12}{'S1 off':>8}{'S1 stn':>8}{'S1 land':>8}{'S1 len':>8}"
            f"{'S2 off':>8}{'S2 stn':>8}{'S2 land*':>9}{'S2 len*':>8}"]
    for n in plan.launch_order:
        role = "%s %d" % plan.roles[n]
        rows.append(f"{n:<26}{role:<12}{t1 + s1['takeoff_rel'][n]:8.0f}{t1 + s1['on_station_rel'][n]:8.0f}"
                    f"{t1 + s1['landing_rel'][n]:8.0f}{s1['sortie_s'][n]:8.0f}"
                    f"{l2 + s2['takeoff_rel'][n]:8.0f}{l2 + s2['on_station_rel'][n]:8.0f}"
                    f"{l2 + s2['landing_rel_at_limit'][n]:9.0f}{s2['sortie_s_at_limit'][n]:8.0f}")
    for n in plan.spares:
        rows.append(f"{n:<26}{'spare':<12}  parked on its pad (column 3/4) unless a relay is lost")
    rows.append("(* sortie 2 at its battery limit; it ends earlier when all markers are reported)")
    for p in s["problems"]:
        rows.append("PROBLEM: " + p)
    return "\n".join(head + rows)


def plan_mission(cfg, params, manifest, extent=None, t_start=0.0, _cut=0):
    """The full plan (T7r2). extent: override of the search area (small test flights);
    t_start: expected sim time of the first take-off (for the absolute sortie-2 timeline)."""
    from mission.chain import Chain, check_chain, gap_free_share, pull_in_turn, relay_count as chain_relays
    from mission.pads import choose_spare, landing_pads, pair_groups
    from mission.safety import fence_from_config
    m, acfg, pcfg = cfg["mission"], cfg["agents"], cfg["planner"]
    from mission.world import check_layers
    bad_layers = check_layers(cfg, params)            # T11 item 4: the three heights against R_SAFE
    if bad_layers:
        raise PlanError("layers refused: " + "; ".join(bad_layers))
    alt = cfg["survey_alt_m"]
    ext = extent or manifest["roi"]["mission_extent_enu"]
    lanes = plan_lanes_85(cfg, params, ext, alt)
    gx, gy, _ = manifest["gcs"]["pose_enu"][:3]
    gcs = (float(gx), float(gy), float(acfg["gcs_antenna_m"]))
    fence = fence_from_config(cfg)
    spawn = {v["name"]: tuple(float(c) for c in v["spawn"]["enu"][:2]) for v in manifest["vehicles"]}
    grid = list(spawn.values())
    if len(manifest["vehicles"]) >= 6:            # the kit's full grid (spawned pads + the empty ones)
        grid = _kit_grid(manifest)
    hop_limit = pcfg["hop_margin"] * params["R_COMM"]
    geo = Chain(fence, gcs, grid, alt, m["relay_pad_clear_m"])
    n_s = len(lanes.xs)
    cc = cfg.get("conductor") or {}
    try:
        n_r = chain_relays_85(cfg, params, geo, lanes.xs[0], lanes.y_turn)
    except PlanError:
        # T12-10: the D50 chain is only the fallback when column relays fit; with Dev 3's wide
        # pad field its first relay cannot keep relay_pad_clear_m from every pad. Columns decide.
        if m.get("relays", "chain") != "columns" and cc.get("relays") != "columns":
            raise
        # (T12-8, Dev 1: the in-flight conductor builds its roster from this count before its own
        # column search hands the relays it does not need to the spares: start from the most)
        n_r = int(cc.get("columns_max", 8)) if m.get("mode") == "inflight" else 0
    ts_columns = None
    if m.get("mode", "two_sortie") == "two_sortie" and m.get("relays", "chain") == "columns":
        # T11 Review 1 item 4a: the two-sortie mission with column relays (on two heights when
        # conductor.column_alt_layer allows), the same search as the conductor's; none -> chain
        from mission.conductor.columns import ColumnGeo, two_sortie_columns
        try:
            ts_columns = two_sortie_columns(cfg, params, manifest)
        except ValueError as e:
            m["columns_found"] = dict(error=str(e))
        if ts_columns is not None:
            geo = ColumnGeo(fence, gcs, ts_columns, alt, grid, m["relay_pad_clear_m"])
    if m.get("mode", "two_sortie") == "two_sortie" and m.get("relays") == "gateways":
        # T11 part B 3b / T12 Review 2 item 3: Stage 1's two gateways + link (mission/gateways.py)
        from mission.gateways import search_gateways
        try:
            geo = search_gateways(cfg, params, gcs, lanes.xs[0], lanes.y_turn, fence, grid)
        except ValueError as e:
            raise PlanError(f"relays: gateways: {e}")
        ts_columns = {"zs": sorted(set(geo.zs_link) | {q[2] for q in geo.gw}), "gateways": True}
    if ts_columns is not None and m.get("mode", "two_sortie") == "two_sortie":
        if True:
            n_r = geo.n
            zs = set(ts_columns["zs"])
            out0 = float(cfg["transit_out_alt_m"])
            keep_out = bool(m.get("launch_stack") and m.get("launch_track_m"))      # T12-8
            if any(abs(z - out0) < float(params["R_SAFE"]) for z in zs - {float(alt)}) and keep_out:
                # T12-8: the launch keeps the OUT layer on tracks launch_track_m beside the relays'
                # rest row; the recall flies the HOME layer (its offset tracks, T12-3)
                back = float(cfg["transit_back_alt_m"])
                m["recall_alt_m"] = back
                m["gate_wait_alt_m"] = out0
                if m.get("launch_layer") == "home":
                    # T12-20: launch on the HOME layer (tracks launch_track_m beside the relays' rest
                    # row, >= one layer above them): the stacked launch can then release the next
                    # group once the one before is R_SAFE + margin above its pads. On the OUT layer
                    # (26 m at work 50 m) it never is, and each group waited until the one before had
                    # flown ~25 m sideways: 22-24 s per group in the dry runs (model 16.6 s).
                    cfg["transit_out_alt_m"] = back
            elif any(abs(z - out0) < float(params["R_SAFE"]) for z in zs - {float(alt)}):
                # T11-12: the relays' second layer is the OUT layer; the drones going out and
                # the trickle recall fly the HOME layer instead (two-sortie traffic goes one way
                # at a time); a drone waiting at its gate waits on the old OUT layer, which is
                # clear of the relays there
                back = float(cfg["transit_back_alt_m"])
                cfg["transit_out_alt_m"] = back
                m["recall_alt_m"] = back
                m["gate_wait_alt_m"] = out0
    if m.get("mode") in ("conductor", "inflight") and cc.get("relays") == "columns":
        # T11 item 3: the columns for this world and these parameters (or D50's chain when none
        # fit, T11-5). Written into cfg["conductor"] in place, so the conductor built from this
        # cfg, the launch and the drones read the same numbers. The column layout may need more
        # relays than the chain; the launch then flies only the columns (columns.launch_columns).
        from mission.conductor.columns import resolve_or_chain
        resolve_or_chain(cfg, params, manifest)
        if cc.get("relays") == "columns":
            n_r = max(n_r, len(cc["columns_x"]))
    if n_r <= 0:
        raise PlanError("no relay layout fits (column search: "
                        f"{(m.get('columns_found') or {}).get('error', 'none')}; D50 chain refused)")
    names = [v["name"] for v in manifest["vehicles"]]
    n_spares = int(m.get("spares", 1))
    # T12 Review 2 item 1 (D76): the hard limit on the whole fleet, spares included
    lim = ((cfg.get("fleet") or {}).get("max_drones") or {}).get(m.get("mode", "two_sortie"))
    short = (lim is not None and n_s + n_r + n_spares > int(lim)) or len(names) < n_s + n_r
    if short and m.get("degrade", True) and m.get("mode", "two_sortie") == "two_sortie" and _cut < 12:
        # T12-33: more drones than the limit or than the manifest has: fly fewer lanes (east end
        # dropped) and say what is lost (T12 Review 5 item 2), as for a timeline that does not fit
        e2 = [ext[0], ext[1] - lanes.spacing, ext[2], ext[3]]
        if e2[1] - e2[0] > 2 * lanes.spacing:
            if _cut == 0:
                m["degrade_full_extent"] = list(ext)
            p2 = plan_mission(cfg, params, manifest, extent=e2, t_start=t_start, _cut=_cut + 1)
            if p2.info.get("degraded_lost") is None:
                fx = m.get("degrade_full_extent", list(ext))
                lost = f"x {p2.info['extent'][1]:.0f} to {fx[1]:.0f} m (the east {fx[1] - p2.info['extent'][1]:.0f} m of the forest)"
                t2 = p2.sorties["timeline"]
                t2["choice"] = t2.get("choice", "") + f" FEWER LANES: {p2.info['surveyors']} lanes (drones: " \
                    f"{len(names)} in the manifest, limit {lim}); not swept after {m['last_marker_s']} s: {lost}."
                p2.info["degraded_lost"] = lost
                p2.info["timeline_text"] = timeline_table(p2)
            return p2
    if lim is not None and n_s + n_r + n_spares > int(lim):
        raise PlanError(f"the plan needs {n_s + n_r + n_spares} drones ({n_s} surveyors + {n_r} relays + "
                        f"{n_spares} spare(s)); fleet.max_drones for mode {m.get('mode', 'two_sortie')} is {lim}")
    if len(names) < n_s + n_r:
        raise PlanError(f"the plan needs {n_s + n_r} drones ({n_s} surveyors + {n_r} relays) + {n_spares} "
                        f"spare(s), the manifest has {len(names)}")
    spares = []
    if n_spares and len(names) >= n_s + n_r + n_spares:
        spares = choose_spare({n: spawn[n] for n in names[:n_s + n_r + n_spares]}, tuple(m["spare_columns"]),
                              n_spares)
    use = [n for n in names if n not in spares][:n_s + n_r]
    pads = {n: spawn[n] for n in use}
    groups = group_pads(pads, m["parallel_pad_sep_m"], m["launch_group_max"])
    role_order = [("relay", k) for k in range(n_r)] + [("surveyor", i) for i in range(n_s)]
    roles = roles_for_pads(groups, role_order)
    by_role = {r: n for n, r in roles.items()}
    launch_order = [by_role[r] for r in role_order]
    groups.sort(key=lambda g: min(launch_order.index(n) for n in g))
    lane_x = {i: lanes.xs[i] for i in range(n_s)}
    chain = [by_role[("surveyor", i)] for i in reversed(range(n_s))] + \
            [by_role[("relay", k)] for k in reversed(range(n_r))] + [GCS_NAME]
    spine_order = [by_role[("relay", k)] for k in range(n_r)] + [by_role[("surveyor", i)] for i in range(n_s)]
    trickle = list(reversed(spine_order))       # east end first, relays (far to near) last
    home = landing_pads(trickle, grid, tuple(m["home_columns"]), m["parallel_pad_sep_m"])
    for sp in spares:
        home[sp] = spawn[sp]
    g2 = pair_groups(list(reversed(trickle)), home, m["parallel_pad_sep_m"], m["launch_group_max"])
    v, a, smooth = cfg["speed_mps"], cfg["accel_mps2"], cfg["fleet"]["route_smoothing_s"]
    pass_s = pass_time(lanes.y_turn, v, a) + smooth
    max_sweep = 2 * m["plan_fraction"] * params["T_MAX_BATTERY"] * 60.0
    passes = int(math.ceil(max_sweep / pass_s)) + 4
    px = [p[0] for p in grid]
    py = [p[1] for p in grid]
    mg = m["apron_margin_m"]
    plan = MissionPlan(
        gcs_xyz=gcs, alt=alt, out_alt=cfg["transit_out_alt_m"],
        back_alt=cfg["transit_back_alt_m"], y_turn=lanes.y_turn, roles=roles, lane_x=lane_x,
        n_relays=n_r, pads=dict(pads), chain=chain, launch_groups=groups, launch_order=launch_order,
        spine_order=spine_order, corridor_y={}, route_args=(passes, v, a, smooth),
        queue_first_m=m["queue_first_m"], queue_spacing_m=m["queue_spacing_m"],
        land_from_m=m["land_from_m"], descent_mps=m["descent_mps"],
        apron_box=(min(px) - mg, max(px) + mg, min(py) - mg, max(py) + mg), apron_top_m=m["apron_top_m"],
        sweep_end_after_first_takeoff_s=0.0, roi_count=int(manifest["roi"].get("roi_count", 10)),
        apron_clear_m=acfg["apron_clear_m"],
        relay_geo=geo, fence=fence, spares=spares, spawn_pads={n: spawn[n] for n in use + spares},
        home_pads=home, trickle_order=trickle, track_m=m["track_m"],
        gate_x=max(px) + m["gate_from_pads_m"], pad_sep_m=m["parallel_pad_sep_m"],
        relay_keys={by_role[("relay", k)]: k for k in range(n_r)},
        sorties={"groups": {1: groups, 2: g2}})
    if m.get("launch_stack") and m.get("launch_track_m"):
        plan.launch_track_m = float(m["launch_track_m"])                      # T12-8 (out_route)
    if m.get("recall_offset"):
        # T12-3: the surveyors' trip home on a track beside the stopped line (home_route)
        plan.recall_offset_m = float(m["recall_offset_m"])
        plan.recall_merge_back_m = float(m.get("recall_merge_back_m", 0.0))
    tl = plan_sorties(plan, cfg, params, t_start)
    plan.sorties["timeline"] = tl
    plan.sweep_end_after_first_takeoff_s = tl["s1"]["sweep_end_rel"]
    info_c, problems_c = check_chain(geo, lanes.xs, lanes.y_turn, n_r, hop_limit,
                                     params["R_COMM"] * cfg["radio"]["dist_loss_start"],
                                     params["R_SAFE"] + m["relay_sep_extra_m"], step_m=2.0)
    try:
        two_loss_y = pull_in_turn(geo, lanes.xs[0], lanes.y_turn, n_r - 2, hop_limit) if n_r >= 2 else None
    except PlanError as e:                   # columns: two losses are not planned for (T11 Review 1)
        two_loss_y = f"none: {e}"
    gap_share, gap_y = gap_free_share(geo, lanes.xs[0], lanes.y_turn, n_r, params["R_COMM"], step_m=2.0)
    route_problems = []
    for n in use:
        for k in (1, 2):
            pad = plan.pad_for(n, k)
            pts = out_route(plan, n, pad, working_point(plan, n, 0.0))
            if not fence.route_inside([pad] + [p[:2] for p in pts]):
                route_problems.append(f"{n}: sortie {k} out route leaves the 5 m margin")
        for y in (lanes.y_turn, -lanes.y_turn, 0.0):
            wp = working_point(plan, n, y)
            if not fence.route_inside([wp] + home_route(plan, n, wp, y, home[n])):
                route_problems.append(f"{n}: home route from y={y:.0f} leaves the 5 m margin")
    plan.info = {
        "surveyors": n_s, "relays": n_r, "spares": spares, "flying": n_s + n_r,
        "extent": list(ext), "lanes_x": [round(x, 2) for x in lanes.xs], "spacing_m": round(lanes.spacing, 2),
        "y_turn_m": round(lanes.y_turn, 2), "pass_s": round(pass_s, 2),
        "roles": {n: list(r) for n, r in roles.items()}, "launch_groups": groups, "launch_groups_s2": g2,
        "chain": chain, "trickle_order": trickle,
        "fence_polygon": [list(p) for p in fence.polygon] if hasattr(fence, "polygon") else None,   # D55
        "spawn_pads": {n: list(p) for n, p in plan.spawn_pads.items()},
        "home_pads": {n: list(p) for n, p in home.items()},
        "relay_chain_check": info_c, "relay_chain_problems": problems_c,
        "two_loss_turn_y_m": two_loss_y, "no_gap_at_loss": {"share": round(gap_share, 3), "within_y_m": gap_y},
        "route_problems": route_problems, "gate_x": plan.gate_x,
        "sortie_cap_s": tl["cap_s"], "sweep_end_after_first_takeoff_s": tl["s1"]["sweep_end_rel"],
        "timeline": tl,
        "expected": {"start_t": tl["s1"]["start_rel"], "takeoff": tl["s1"]["takeoff_rel"],
                     "on_station": tl["s1"]["on_station_rel"], "landing": tl["s1"]["landing_rel"],
                     "sortie_s": tl["s1"]["sortie_s"]},
    }
    plan.info["timeline_text"] = timeline_table(plan)
    # T11-9: the sortie timeline's problems are the TWO-SORTIE mission's (D49); an in-flight plan
    # (modes inflight / conductor) keeps its line by handovers, so they are reported, not refused
    inflight_mode = m.get("mode") in ("inflight", "conductor")
    plan.info["two_sortie_problems"] = tl["problems"]
    # T11-10: with column relays (found and checked by columns.search_columns) D50's chain check
    # does not describe the relays that fly; reported, not refused
    columns = (inflight_mode and cc.get("relays") == "columns") or ts_columns is not None
    plan.info["chain_problems_not_flown"] = problems_c if columns else []
    if (not inflight_mode and tl.get("mode") == "one_sortie" and not tl["one"]["covers"]
            and m.get("degrade", True) and _cut < 12):
        # T12-33: even one sortie does not cover the whole forest after the last marker: fly fewer lanes
        # (the east end dropped one lane spacing at a time) until the one sortie fits its battery, and
        # say which strip is not swept after last_marker_s (T12 Review 5 item 2: "use the most that fit
        # and say what is lost").
        full = list(manifest["roi"]["mission_extent_enu"]) if extent is None and _cut == 0 else list(ext)
        if _cut == 0:
            m["degrade_full_extent"] = full
        e2 = [ext[0], ext[1] - lanes.spacing, ext[2], ext[3]]
        if e2[1] - e2[0] > 2 * lanes.spacing:
            p2 = plan_mission(cfg, params, manifest, extent=e2, t_start=t_start, _cut=_cut + 1)
            fx = m.get("degrade_full_extent", full)
            t2 = p2.sorties["timeline"]
            lost = f"x {p2.info['extent'][1]:.0f} to {fx[1]:.0f} m (the east {fx[1] - p2.info['extent'][1]:.0f} m of the forest)"
            if p2.info.get("degraded_lost") is None:
                t2["choice"] = t2.get("choice", "") + f" FEWER LANES: {p2.info['surveyors']} lanes; not swept " \
                    f"after {m['last_marker_s']} s: {lost}."
                p2.info["degraded_lost"] = lost
                p2.info["timeline_text"] = timeline_table(p2)
            return p2
    bad = ([] if inflight_mode else tl["problems"]) + ([] if columns else problems_c) + route_problems
    if bad and m.get("refuse_bad_plan", True):
        raise PlanError("plan refused: " + "; ".join(bad) + "\n" + plan.info["timeline_text"])
    return plan


def _kit_grid(manifest):
    """Every pad of the layout in use (mission/pad_layout.py, T12 Rev 2; default = the kit's shipped
    4 rows x 6 columns, 6 m apart, centred on the GCS, row 0 nearest the forest), including pads
    with no drone on them."""
    from mission.pad_layout import grid
    return grid(manifest)
