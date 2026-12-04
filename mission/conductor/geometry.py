"""
geometry.py - where everything is, for the conductor (T10 part A, items 5a and 6).

ONE place that answers "where is ...":
    place(pos)            the working place of a position (a lane's surveyor, a relay), every grid step
    beside(pos, side)     the point beside it where a spare waits before the handover
    relay_place(key, t) / relay_beside(key, side, t)
                          the same for relays at a time t. Every relay position in the conductor
                          comes through these two, so the layout can be switched by config
                          (conductor.relays: chain | columns, D71; the columns are Dev 2's
                          mission/conductor/columns.py, applied in build_planner).
    fixes                 the hold fixes at the HOME layer (design 4.3)
    inside_v(x, y)        the D55 V corridor + forest (vectorised), used by the fence check

Positions are written (kind, index): ("surveyor", lane) or ("relay", key).
The shapes are T9's (mission/swap_plan.py SwapPlanner): this file only reads them.
"""
import math

import numpy as np

from mission.safety import fence_polygon


def conductor_cfg(cfg):
    """The config for mission.mode conductor: mode inflight's layers and V corridor, with the V
    at conductor.v_edge_half_width_m (task item 6). Returns a changed copy."""
    from mission.swaps import apply_inflight_layers
    c = cfg["conductor"]
    cfg = dict(cfg)
    cfg["mission"] = dict(cfg["mission"], mode="inflight")      # T9's geometry and builders
    geo = dict(cfg["geofence"])
    geo["v"] = dict(geo["v"], edge_half_width_m=float(c["v_edge_half_width_m"]))
    cfg["geofence"] = geo
    cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=float(c["margin_m"]), ride_slack_s=0.0,
                        top_settle_s=float(c.get("climb_settle_s", 0.0)))      # (T10-A21: a pause at the top of every climb)
    cfg["swaps"]["lift_hover_s"] = float(c.get("lift_hover_s") or 0.0)         # (T12-41)
    cfg["swaps"]["lift_hover_z_m"] = float(c.get("takeoff_alt_m", 2.0))
    if c.get("tired_v3d_mps"):
        cfg["swaps"]["tired_v3d_mps"] = float(c["tired_v3d_mps"])      # (T12-4: a climb home the governor lets through)
    if c.get("join_direct"):
        cfg["swaps"]["join_direct"] = True                              # (T12-33)
    if c.get("relay_vertical"):
        cfg["swaps"]["relay_vertical"] = True                           # (T12-13)
    if c.get("transit_mps"):
        cfg["swaps"]["transit_speed_mps"] = float(c["transit_mps"])     # (T12-7: legs out and home faster than the line)
        cfg["swaps"]["ride_ramp"] = True                                # (T12-21: a ride's target speeds up smoothly)
    if c.get("ride_mps"):
        # T10-A23: the rides (T9's rider) no faster than this, pursuit included: a drone that is
        # behind can only make it up with the speed left under the 10 m/s cap
        cfg["swaps"].update(ride_speed_mps=float(c["ride_mps"]), catch_speed_mps=float(c["ride_mps"]))
    apply_inflight_layers(cfg)
    return cfg


def build_planner(cfg, params, man, n_spares=11, takeoff=None, t0=None):
    """T9's SwapPlanner (geometry + flight builders) for the conductor, as t9_design.build makes
    it. Returns (planner, spares {name: pad}, cfg used).
    takeoff / t0: the formation's REAL take-off times and the real START (abs sim s), as the GCS
    saw them (the live mission); left out, the planner's model timeline is used (dry tools)."""
    from mission.mission_plan import _kit_grid, plan_mission
    from mission.swap_plan import SwapPlanner
    cfg = conductor_cfg(cfg)
    # D76 / T12 Review 2 item 1: the in-flight mission may use at most fleet.max_drones.inflight
    # drones in total. Every drone in the manifest is spawned, so the manifest itself counts.
    limit = ((cfg.get("fleet") or {}).get("max_drones") or {}).get("inflight")
    if limit is not None and len(man["vehicles"]) > int(limit):
        from mission.planner import PlanError
        raise PlanError(f"the in-flight mission may use at most {int(limit)} drones (fleet.max_drones.inflight, D76); "
                        f"this manifest has {len(man['vehicles'])}")
    plan = plan_mission(cfg, params, man)
    tl = plan.sorties["timeline"]
    model_t0 = tl["s1"]["start_rel"]
    sw = cfg.get("swaps", {})
    end_t = float(cfg["mission"]["last_marker_s"]) + float(sw.get("plan_end_cycles", 1)) * tl["cycle_s"]
    shift = 0.0 if t0 is None else float(t0) - model_t0
    t0 = model_t0 + shift
    # T12-63 (inf_cam7, inf_head_s2): the last site appears at last_marker_s of SIM time whenever START
    # was, so the end never moves EARLIER than the model's. The live in-flight mission STARTs at the
    # first take-off (about 14 s), 260 s before the model's START: with the plain shift the mission
    # ended at 1,737 s, the east lanes were recalled before 1,800 s and the last site was never swept.
    # A START later than the model's still moves the end later (the line's phase moves with START).
    end_t += max(shift, 0.0)
    # (a drone whose real take-off was not seen: the model's, moved with START)
    takeoff = dict({n: t + shift for n, t in tl["s1"]["takeoff_rel"].items()}, **(takeoff or {}))
    roster = {"surveyor": {}, "relay": {}}
    for n, (k, i) in plan.roles.items():
        roster[k][i] = n
    used = set(plan.roles)
    rot = [v for v in man["vehicles"] if v["name"] in plan.spares] + \
        [v for v in man["vehicles"] if v["name"] not in used and v["name"] not in plan.spares]
    # T12-6 (Rev 2, D74: as many drones as needed): conductor.spares_max, when set, replaces the 11
    rot = rot[:int(cfg["conductor"].get("spares_max") or n_spares)]
    spares = {v["name"]: tuple(float(c) for c in v["spawn"]["enu"][:2]) for v in rot}
    sp = SwapPlanner(plan, cfg, params, roster, takeoff,
                     {n: ("surveyor", p) for n, p in spares.items()}, t0, end_t, _kit_grid(man),
                     busy_until=max(takeoff.values()) + float(sw.get("after_launch_s", 30.0)), failure_spares=[])
    if str(cfg["conductor"].get("relays", "chain")) == "columns":
        # D71 / Review 1 item 3 (Dev 2's columns.py): the columns are written into the planner's
        # own relay arrays, so T9's builders follow them; the relays not needed become spares
        from mission.conductor.columns import apply_columns
        spares = apply_columns(sp, spares, cfg, man)
    if limit is not None:
        working = len(sp.roster["surveyor"]) + len(sp.roster["relay"])
        if working + 1 > int(limit):
            from mission.planner import PlanError
            raise PlanError(f"the in-flight plan needs {working} working drones and at least one spare, more than "
                            f"the {int(limit)} allowed (fleet.max_drones.inflight, D76)")
        zs = cfg["conductor"].get("columns_z")
        if cfg["conductor"].get("columns_3d") and zs:
            # T12-9: the conductor flies the column relays on the heights the search chose (Dev 2's
            # columns_z): every relay place, wait beside, way in and way home uses sp.ralt(key)
            keys = sorted(sp.roster["relay"])
            sp.relay_alt = {k: float(zs[j]) for j, k in enumerate(keys) if j < len(zs)}
    return sp, spares, cfg


class Geometry:
    def __init__(self, sp, cfg, man):
        self.sp, self.sc, self.g, self.plan, self.cfg = sp, sp.sc, sp.grid, sp.plan, cfg
        self.c = cfg["conductor"]
        g, sc = self.g, self.sc
        self.n = g.n
        self.ts = g.times(0, g.n)
        self.gcs = np.array(self.plan.gcs_xyz, float)
        self.layout = str(self.c.get("relays", "chain"))
        self.relay_keys = sorted(sp.roster["relay"])
        xs = sorted(self.plan.lane_x.values())
        self.half_lane = (xs[1] - xs[0]) / 2.0 if len(xs) > 1 else 27.0
        self.fixes = [tuple(float(v) for v in f) for f in self.c["fixes"]]
        self.all_pads = sorted({tuple(float(c) for c in v["spawn"]["enu"][:2]) for v in man["vehicles"]})
        self.spawn_pad = {v["name"]: tuple(float(c) for c in v["spawn"]["enu"][:2]) for v in man["vehicles"]}
        # the V's numbers (for the vectorised inside test) and the polygon (for exact depths)
        v = cfg["geofence"]["v"]
        self.v_gx, self.v_gw = float(v["gcs_x"]), float(v["gcs_half_width_m"])
        self.v_ex, self.v_ew = float(v["edge_x"]), float(v["edge_half_width_m"])
        poly = np.array(fence_polygon(cfg), float)
        self.x_west = float(poly[:, 0].min())
        self.x_east, self.y_half = float(poly[:, 0].max()), float(np.abs(poly[:, 1]).max())
        self._place, self._beside = {}, {}
        # T12 Review 2 item 4 (respace.py): every lane's x at every grid step (it moves when the
        # lanes close a lost surveyor's gap); place() and beside() read it
        self.lane_xt = {k: np.full(self.n, float(x)) for k, x in self.plan.lane_x.items()}

    def invalidate(self):
        """The lanes moved: places and beside points are worked out again when asked."""
        self._place.clear()
        self._beside.clear()

    # ------------------------------------------------------------------ grid helpers
    def i(self, t):
        return max(0, min(self.n - 1, self.g.i(t)))

    def positions(self):
        return [("surveyor", lane) for lane in sorted(self.plan.lane_x)] + [("relay", k) for k in self.relay_keys]

    # ------------------------------------------------------------------ relays: the ONE place
    def _relay_place_all(self, key):
        """(n, 2) the place of relay `key` at every grid step. Both layouts are read from the
        planner's relay arrays (sp.rel): D50's chain as T9 made it, or D71's columns as
        columns.apply_columns wrote them there when the planner was built (build_planner)."""
        j = self.relay_keys.index(key)
        return self.sp.rel[len(self.relay_keys)][:, j].copy()

    def _relay_beside_all(self, key, side):
        """(n, 2) the point beside relay `key`; side = (sign, degrees). T9's relay_side_xy, for
        both layouts (the builders fly to the same point)."""
        sign, deg = side
        a = np.zeros((self.n, 2))
        for i in range(self.n):
            a[i] = self.sp.relay_side_xy(i, key, sign, deg)
        return a

    def relay_place(self, key, t):
        """(x, y, z) of relay `key`'s place at sim time t."""
        return self.place(("relay", key))[self.i(t)]

    def relay_beside(self, key, side, t):
        """(x, y, z) of the wait beside relay `key` at sim time t; side = (sign, degrees)."""
        return self.beside(("relay", key), side)[self.i(t)]

    # ------------------------------------------------------------------ places and beside points
    def place(self, pos):
        """(n, 3): where the working drone of `pos` is at every grid step."""
        if pos not in self._place:
            a = np.zeros((self.n, 3))
            a[:, 2] = self.sc.alt
            if pos[0] == "surveyor":
                a[:, 0] = self.lane_xt[pos[1]]
                a[:, 1] = self.sp.ly
            else:
                a[:, :2] = self._relay_place_all(pos[1])
                a[:, 2] = self.sp.ralt(pos[1])            # (T12-9: two-height columns)
            self._place[pos] = a
        return self._place[pos]

    def beside(self, pos, side):
        """(n, 3): the wait beside `pos`. Lane: side = +1 / -1 (east / west, half a lane).
        Relay: side = (sign, degrees)."""
        side = tuple(side) if pos[0] == "relay" else side
        key = (pos, side)
        if key not in self._beside:
            a = self.place(pos).copy()
            if pos[0] == "surveyor":
                a[:, 0] += side * self.half_lane
            elif self.sc.relay_vertical:
                a[:, 2] = self.sc.out_alt                 # (T12-13: the wait is straight above the place)
            else:
                a[:, :2] = self._relay_beside_all(pos[1], side)
            self._beside[key] = a
        return self._beside[key]

    def side_options(self, pos):
        if pos[0] == "surveyor":
            sides = [int(s) for s in self.c["lane_sides"]]
            # the east-most lane's east side is outside the line: the other side first. T12-16: only
            # where that east point really is outside the fence (the 500 m V); in the 1 km rectangle
            # it is inside, and the west side is the waiting point of the next lane's spare.
            if pos[1] == min(self.plan.lane_x) and self.c.get("lane_side_clear_relays", False):
                # T12-23: a waiting side that EVER comes within the separation of a relay's place is
                # no option (the west side of the west lane is 18 m from the last relay column when
                # the line is near the centre; a lift is checked only check_tail_s past its handover,
                # so such a wait was granted, could not be certified later, and ended in a brake storm)
                sep = float(self.c["margin_m"]) + float(self.c.get("_r_safe", 20.0))
                ok = []
                for sd in sides:
                    b = self.beside(pos, sd)
                    if all(np.linalg.norm(b - self.place(("relay", k)), axis=1).min() >= sep for k in self.relay_keys):
                        ok.append(sd)
                return ok or sides
            if pos[1] < max(self.plan.lane_x):
                return sides
            x_east = self.plan.lane_x[pos[1]] + self.half_lane
            inside = bool(self.inside_v(np.array([x_east]), np.array([0.0]), float(self.c["fence_margin_m"]) + 2.0)[0])
            return sides if inside else sides[::-1]
        if self.sc.relay_vertical:
            return [(1, 0.0)]                             # (T12-13: one way in: from above)
        return [(int(s), float(d)) for s, d in self.c["relay_sides"]]

    def side_dist(self, pos):
        return self.half_lane if pos[0] == "surveyor" else self.sc.relay_side_m

    def fix_xy(self, k):
        return self.fixes[k]

    # ------------------------------------------------------------------ the fence
    def inside_v(self, X, Y, margin):
        """Vectorised: is (X, Y) at least `margin` m inside the D55 V corridor + forest square?"""
        gx, gw, ex, ew = self.v_gx, self.v_gw, self.v_ex, self.v_ew
        hw = np.where(X <= gx, gw, gw + (ew - gw) * (X - gx) / (ex - gx))
        corr = (X >= self.x_west + margin) & (X <= ex) & (np.abs(Y) <= hw - margin)
        forest = (X > ex - margin) & (X <= self.x_east - margin) & (np.abs(Y) <= self.y_half - margin) & \
            ((X >= ex + margin) | (np.abs(Y) <= ew - margin))
        return corr | forest

    def pull_inside(self, XY, margin, mode="y"):
        """(k, 2) copy of XY with the points outside the V (less than `margin` m inside its edge)
        moved back in (T10 Review 1). Points already inside are left as they are.
        mode "y": straight toward the centre line (y = 0), to `margin` inside the corridor's edge
                  (the corridor and the strip of the forest right at its mouth);
        mode "x": points beside the corridor's mouth (wider than the mouth, west of the forest's
                  wall) straight east, to `margin` inside the forest."""
        gx, gw, ex, ew = self.v_gx, self.v_gw, self.v_ex, self.v_ew
        out = np.array(XY, float)
        X, Y = out[:, 0], out[:, 1]
        if mode == "x":
            wide = (np.abs(Y) > ew - margin) & (X < ex + margin)
            out[:, 0] = np.where(wide, ex + margin, X)
            return out
        Xc = np.minimum(X, ex)
        hw = np.maximum(np.where(Xc <= gx, gw, gw + (ew - gw) * (Xc - gx) / (ex - gx)) - margin, 0.0)
        out[:, 1] = np.where(X <= ex + margin, np.clip(Y, -hw, hw), Y)
        return out


def start_stop(dist, v, a):
    """Time to move `dist` from rest to rest with top speed v and acceleration a."""
    from mission.mission_plan import start_stop_time
    return start_stop_time(dist, v, a, a) if dist > 1e-9 else 0.0


def dist2(p, q):
    return math.dist((p[0], p[1]), (q[0], q[1]))
