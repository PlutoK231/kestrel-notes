"""
columns.py - column relays for the conductor (D71; task T10 part B0 item 2; Review 1 item 3; Dev 2).

conductor.relays: columns. Instead of D50's chain of 4 relays that bends with the line, 3 relays
stand on fixed x and move only north-south, at a fraction of the line's y:

    relay k at (conductor.columns_x[k], conductor.columns_y_frac[k] x line y)

Dev 2's numbers (Review 1 item 3): x = -310 / -278 / -247 at 0.15 / 0.30 / 0.65. Longest hop
86.0 m, closest pair 25.6-25.7 m, fence margin 3.5 m in the +-100 m V; lane 0's east beside point and
both of lane 1's stay free (the Manager's first numbers put a relay 1.3 m from them, T10-P-4).

How: T9's builders (SwapPlanner) read EVERY relay position from sp.rel[n] (relay_place,
relay_side_xy: the place, the beside points, the trips out and home). So the columns are written
into sp.rel[3] and the relay roster is cut to 3 keys; every builder then follows the columns with
no other change. The relay drones beyond the columns (the 4th) are not needed: each one becomes a
spare on its own spawn pad.

apply_columns() changes sp in place and returns the spares dict with the freed relay drones added.

WIRING (for Dev 1, geometry.py; Review 1 item 3 "a few lines"):
  1. build_planner: `if cfg["conductor"]["relays"] == "columns": spares = apply_columns(sp, spares, cfg, man)`
  2. Geometry: with the columns in sp.rel, the relay places AND beside points must come from sp.rel
     (the "chain" path: sp.rel + sp.relay_side_xy), like the builders. Geometry's own "columns"
     branch puts the beside point relay_side_m due east / west: for the column at x = -247 the
     east point is x = -219, 2.4 m from lane 0 (x = -221.4); measured: cert_lost and a committed
     pair of 2.36 m at 1134 s in seeds 1 and 4. So: treat "columns" like "chain" in Geometry.
  Measured that way (Dev 1's runner, 8 seeds, commit cb21cc47): docs/results/T10.md, Dev 2, Review 1.

Open for the live mission (item 5): T7r2's launch flies 4 relays; in columns mode the launch must
leave the 4th on its pad (the conductor counts it as a spare from START).

T11 (part B item 3; Dev 2): the columns are FOUND for the world and the parameters, not typed in.
With conductor.columns_auto, search_columns() looks for the fewest relays (and then the layout with
the most room) such that, for every position of the line (its y from -y_turn to +y_turn):
    every hop (GCS antenna -> relay 1 -> ... -> relay n -> the west lane's surveyor) <= hop_margin x R_COMM,
    every relay >= R_SAFE + conductor.margin_m from every other relay, from the west lane's
        surveyor and from the two points beside it where a lane spare waits (half a lane east / west),
    every relay >= agents.relay_pad_clear_m from every pad (horizontally; D50) and inside the fence
        by geofence.plan_margin_m.
R_COMM and R_SAFE come from test/params.yaml, so the layout follows the organisers' values.
resolve_columns() writes the result into cfg (conductor.columns_x / columns_y_frac), so the
conductor, the launch and every drone's ConductorDrone read the same numbers.
"""
import math

import numpy as np


def column_points(cfg):
    c = cfg["conductor"]
    if c.get("columns_auto") and not c.get("columns_found"):
        raise ValueError("conductor.columns_auto: call resolve_columns(cfg, params, manifest) first")
    xs, fs = [float(x) for x in c["columns_x"]], [float(f) for f in c["columns_y_frac"]]
    if len(xs) != len(fs) or not xs:
        raise ValueError("conductor.columns_x and columns_y_frac need the same, non-zero length")
    return list(zip(xs, fs))


def apply_columns(sp, spares, cfg, man):
    """Column relays into T9's SwapPlanner `sp` (in place). Returns the new spares {name: pad}."""
    cols = column_points(cfg)
    keys = sorted(sp.roster["relay"])
    if len(cols) > len(keys):
        raise ValueError(f"{len(cols)} columns but only {len(keys)} relay drones")
    spawn = {v["name"]: tuple(float(c) for c in v["spawn"]["enu"][:2]) for v in man["vehicles"]}
    spares = dict(spares)
    for k in keys[len(cols):]:                       # the relays the columns do not need
        name = sp.roster["relay"].pop(k)
        spares[name] = spawn[name]
    n = sp.grid.n
    arr = np.zeros((n, len(cols), 2))
    for k, (x, f) in enumerate(cols):
        arr[:, k, 0] = x
        arr[:, k, 1] = f * np.asarray(sp.ly, float)[:n]
    sp.rel[len(cols)] = arr
    sp.home_s.clear()                                # trips home were cached for the chain
    sp._core_cache.clear()
    sp._ride_cache.clear()
    return spares


def launch_columns(plan, cfg):
    """Review 2 item 2: T7r2's launch for the column layout. The relays beyond the columns (the
    4th of D50's chain) do not fly: they leave the plan's launch (launch order, launch groups,
    relay keys, radio chain, roles) and stay on their pads as spares, as apply_columns makes them
    for the conductor. The relays that do fly go to their column place before START
    (ConductorDrone.slot_xy). Changes `plan` in place; returns the names left on the ground."""
    n_cols = len(column_points(cfg))
    drop = [n for n, (kind, k) in plan.roles.items() if kind == "relay" and int(k) >= n_cols]
    for n in drop:
        plan.roles.pop(n)
        plan.relay_keys.pop(n, None)
        if n in plan.launch_order:
            plan.launch_order.remove(n)
        if n in plan.chain:
            plan.chain.remove(n)
        if n in plan.trickle_order:
            plan.trickle_order.remove(n)
        if n not in plan.spares:
            plan.spares.append(n)
    plan.launch_groups = [g for g in ([m for m in grp if m not in drop] for grp in plan.launch_groups) if g]
    plan.n_relays = n_cols
    return drop


# ---------------------------------------------------------------------------------------------
# T11 part B item 3: the search
# ---------------------------------------------------------------------------------------------
def column_slack(xs, fs, geo, bs=None, zs=None):
    """The smallest slack (m) of a column layout over every line position; >= 0 = it works.
    geo: dict(gcs=(x, y, z), alt, lane_x, half_lane, ys, hop, sep, pads (k, 2), pad_clear,
    fence (callable depth(x, y)) or None, fence_margin; optional hop_loss). zs: each relay's
    height (T11 Review 1 item 2: alternate relays on another layer; default all at alt).
    Rules: every hop <= hop (T11 Review 1 item 1, the owner's 85 m rule: 0.85 R_COMM); with
    hop_loss (search_columns), losing any ONE relay is closed by re-spacing: the n - 1 survivors
    have a column layout of their own with every hop <= hop_loss (0.95 R_COMM); every pair (3D) >= sep; pads (horizontal) >= pad_clear; inside the fence. Also returns which
    rule binds."""
    xs, fs = np.asarray(xs, float), np.asarray(fs, float)
    n = len(xs)
    bs = np.zeros(n) if bs is None else np.asarray(bs, float)
    zs = np.full(n, float(geo["alt"])) if zs is None else np.asarray(zs, float)
    Y = geo["ys"]
    R = np.stack([np.broadcast_to(xs, (len(Y), n)), np.outer(Y, fs) + bs[None, :],
                  np.broadcast_to(zs, (len(Y), n))], axis=2)                              # (y, n, 3)
    G = np.broadcast_to(np.asarray(geo["gcs"], float), (len(Y), 1, 3))
    S = np.stack([np.full(len(Y), geo["lane_x"]), Y, np.full(len(Y), float(geo["alt"]))], axis=1)
    C = np.concatenate([G, R, S[:, None, :]], axis=1)                                     # the chain
    worst = []
    hops = np.linalg.norm(np.diff(C, axis=1), axis=2)
    worst.append(("hop", geo["hop"] - hops.max()))
    # pairs (3D): relay-relay, relay - the west lane's surveyor and its waiting points
    pts = [S, S + [geo["half_lane"], 0.0, 0.0]] + \
        ([S - [geo["half_lane"], 0.0, 0.0]] if geo.get("beside_west", True) else [])
    m = np.inf
    for i in range(n):
        for j in range(i + 1, n):
            m = min(m, np.linalg.norm(R[:, i] - R[:, j], axis=1).min())
        for P in pts:
            m = min(m, np.linalg.norm(R[:, i] - P, axis=1).min())
    worst.append(("pair", m - geo["sep"]))
    # pads (horizontal, every relay: drones climb through every layer there) and the fence
    pads = geo["pads"]
    d = np.linalg.norm(R[:, :, :2].reshape(-1, 1, 2) - pads[None, :, :], axis=2).min()
    worst.append(("pad", d - geo["pad_clear"]))
    if geo.get("fence") is not None:
        dep = min(geo["fence"](float(x), float(y)) for x, y in R[:, :, :2].reshape(-1, 2)[:: max(1, len(Y) // 24)])
        worst.append(("fence", dep - geo["fence_margin"]))
    name, s_ = min(worst, key=lambda w: w[1])
    return float(s_), name


def search_columns(geo, n_max=12, step_x=8.0, step_f=0.04, min_step_x=0.25, offsets=False):
    """The fewest column relays that work for every line position, then the layout with the most
    slack. Relay k stands at x_k with y = f_k x the line's y (+ b_k, a fixed offset, only with
    offsets=True: tried in T11 and it never helped, so b = 0 by default, the T10 form).
    Returns dict(n, xs, fs, bs, slack, binds, tried) or raises ValueError if none up to n_max.
    Deterministic: a pattern search (coordinate steps, halved when nothing improves) from relays
    spread evenly on the straight line from the GCS to the west lane's far end (offsets starting
    at +-step_x, alternating)."""
    gx = geo["gcs"][0]
    lx = geo["lane_x"]
    y_far = float(np.abs(geo["ys"]).max())
    L = math.hypot(lx - gx, y_far)
    n0 = max(1, int(math.ceil(L / geo["hop"])) - 1)
    tried = []
    if geo.get("hop_loss"):
        # the owner's 85 m rule (T11 Review 1 item 1): n relays at hop (0.85 R_COMM) AND, with any
        # one lost, the n - 1 survivors re-spaced to a layout at hop_loss (0.95 R_COMM), as D50
        g95 = dict(geo, hop=geo["hop_loss"], hop_loss=None)
        r95 = search_columns(g95, n_max=n_max - 1, step_x=step_x, step_f=step_f, min_step_x=min_step_x,
                             offsets=offsets)            # raises when even that has no layout
        n0 = max(n0, r95["n"] + 1)
        tried.append(("n-1 at loss limit", r95["n"], r95["slack"]))
    for n in range(n0, n_max + 1):
        found = [r for r in (_fit(geo, n, zs, step_x, step_f, min_step_x, offsets) for zs in _z_patterns(geo, n))]
        r = max(found, key=lambda r: r["slack"])
        tried.append((n, r["slack"], r["binds"], r["zs"]))
        if r["slack"] >= 0.0:
            out = dict(r, n=n, tried=tried)
            if geo.get("hop_loss"):
                out["loss_layout"] = dict(n=r95["n"], xs=r95["xs"], fs=r95["fs"], zs=r95["zs"], slack=r95["slack"])
            return out
    raise ValueError(f"no column layout with up to {n_max} relays: {[t[:3] for t in tried]}")


def _z_patterns(geo, n):
    """The relays' heights to try (T11 Review 1 item 2): all on the work layer, and, when
    geo["z_alt"] is set (another layer R_SAFE + margin above or below), every second relay there,
    starting with the first or with the second relay."""
    a = float(geo["alt"])
    pats = [[a] * n]
    if geo.get("z_alt") is not None and n > 1:
        b = float(geo["z_alt"])
        pats.append([b if k % 2 == 0 else a for k in range(n)])
        pats.append([a if k % 2 == 0 else b for k in range(n)])
        if geo.get("z_first") in ("alt", "work"):
            # T12-12 (Dev 1): the conductor may fix which relay starts on the other layer. With the
            # relay next to the lanes on the HOME layer, every tired drone's ride home (y = ride_scale
            # x the line's y, the same 0.9 as that relay's column) ran straight through it.
            pats = [pats[1] if geo["z_first"] == "alt" else pats[2]]
    return pats


def _fit(geo, n, zs, step_x, step_f, min_step_x, offsets):
    """The pattern search for n relays at heights zs. Returns dict(xs, fs, bs, zs, slack, binds)."""
    zs = np.asarray(zs, float)
    best = None
    for start in _starts(geo, n, step_x, offsets):
        s0, b0 = column_slack(*start[:2], geo, start[2], zs)
        if best is None or s0 > best:
            (xs, fs, bs), best, binds = start, s0, b0
    sx, sf = step_x, step_f
    moves = ((0, 1), (1, 0), (2, 1)) if offsets else ((0, 1), (1, 0))
    while sx >= min_step_x:
        improved = False
        for k in range(n):
            for which, _ in moves:
                st = sf if which == 1 else sx
                for sgn in (1, -1):
                    v = [xs.copy(), fs.copy(), bs.copy()]
                    v[which][k] += sgn * st
                    v[1][k] = min(1.0, max(0.0, v[1][k]))
                    s2, b2 = column_slack(v[0], v[1], geo, v[2], zs)
                    if s2 > best + 1e-6:
                        (xs, fs, bs), best, binds, improved = v, s2, b2, True
        if not improved:
            sx, sf = sx / 2.0, sf / 2.0
    return dict(xs=[round(float(x), 1) for x in xs], fs=[round(float(f), 3) for f in fs],
                bs=[round(float(b), 1) for b in bs], zs=[float(z) for z in zs], slack=round(best, 2), binds=binds)


def _starts(geo, n, step_x, offsets):
    """Starting layouts for the search: (a) evenly on the straight line from the GCS to the west
    lane's far end; (b) columns spread evenly in x from the first x clear of the pads to R_SAFE +
    margin short of the west lane, with fractions so the far end's hops are even (T11: in the 1 km
    world (a) puts the first relay over the pads and (b) is the only kind that fits)."""
    gx, lx = geo["gcs"][0], geo["lane_x"]
    pads = geo["pads"]
    s_ = np.arange(1, n + 1) / (n + 1.0)
    b = np.array([(step_x if k % 2 else -step_x) for k in range(n)]) if offsets else np.zeros(n)
    out = [(gx + s_ * (lx - gx), s_.copy(), b.copy())]
    x0 = float(pads[:, 0].max()) + geo["pad_clear"]
    x1 = lx - geo["sep"]
    if x1 > x0:
        xs = np.linspace(x0, x1, n) if n > 1 else np.array([x1])
        for f0 in (0.05, 0.1, 0.15, 0.2):
            out.append((xs.copy(), np.linspace(f0, 1.0 - f0, n) if n > 1 else np.array([0.5]), b.copy()))
    return out


def column_geo(cfg, params, manifest, plan_like=None):
    """The search's inputs from the config, the organisers' parameters and the manifest (the
    lanes as the planner makes them)."""
    from mission.mission_plan import _kit_grid, fleet_size
    from mission.safety import fence_from_config
    n_s, _n_r, lanes, gcs = fleet_size(cfg, params, manifest)
    c = cfg["conductor"]
    pc = cfg["planner"]
    r = float(params["R_COMM"])
    hop_m = float(pc["hop_margin"]) * r                              # 0.95: the limit, one relay lost
    sm = float(pc.get("spacing_margin") or pc["hop_margin"])         # 0.85: the owner's rule, all up
    hop = sm * r
    sep = float(params["R_SAFE"]) + float(c.get("margin_m", 4.0))
    cc_first = (cfg.get("conductor") or {}).get("column_first")      # T12-12: null | "alt" | "work"
    z_alt = column_alt_layer(cfg, sep)
    pads = np.array(_kit_grid(manifest) + [tuple(v["spawn"]["enu"][:2]) for v in manifest["vehicles"]], float)
    fence = fence_from_config(cfg)
    half = lanes.spacing / 2.0 if len(lanes.xs) > 1 else lanes.width / 2.0
    return dict(gcs=tuple(gcs), alt=float(cfg["survey_alt_m"]), lane_x=float(lanes.xs[0]), half_lane=half,
                ys=np.linspace(-lanes.y_turn, lanes.y_turn, 95), hop=hop, sep=sep, pads=pads,
                pad_clear=float(c.get("column_pad_clear_m") or cfg["mission"]["relay_pad_clear_m"]),
                fence=getattr(fence, "depth", None), fence_margin=float(cfg["geofence"].get("plan_margin_m", 5.0)),
                beside_west=bool(c.get("west_lane_beside_west", True)), n_lanes=n_s,
                hop_loss=hop_m if sm < float(pc["hop_margin"]) else None, z_alt=z_alt,
                z_first=cc_first)


def column_alt_layer(cfg, sep):
    """T11 Review 1 item 2: the second height for alternate column relays, sep (R_SAFE + margin)
    from the work layer. conductor.column_alt_layer: "off" (all on the work layer), "below",
    "above" or "auto" (below when that is >= layers.min_m, else above), or a height in metres.
    None when off or when it does not fit in [layers.min_m, geofence.z_max]."""
    c = cfg.get("conductor") or {}
    mode = c.get("column_alt_layer", "off")
    if mode in (None, "off", False):
        return None
    a = float(cfg["survey_alt_m"])
    lo = float((cfg.get("layers") or {}).get("min_m", 12.0))
    hi = float(cfg["geofence"]["z_max"])
    if isinstance(mode, (int, float)) and not isinstance(mode, bool):
        z = float(mode)
    elif mode == "below" or (mode == "auto" and a - sep >= lo):
        z = a - sep
    else:
        z = a + sep
    return z if lo - 1e-9 <= z <= hi + 1e-9 else None


def resolve_or_chain(cfg, params, manifest, log=None):
    """resolve_columns, and when no column layout exists, D50's chain (T11-5): conductor.relays is
    set to "chain" and the reason kept in conductor.columns_found. In place; returns cfg."""
    try:
        return resolve_columns(cfg, params, manifest)
    except ValueError as e:
        cfg["conductor"]["relays"] = "chain"
        cfg["conductor"]["columns_found"] = dict(error=str(e))
        if log:
            log(f"T11-5: no column relay layout for R_COMM {params['R_COMM']:g} / R_SAFE {params['R_SAFE']:g}: "
                f"the chain instead ({e})")
        return cfg


def resolve_columns(cfg, params, manifest):
    """conductor.columns_auto: find the columns for this world and these parameters and write them
    into cfg["conductor"] (columns_x, columns_y_frac, columns_found = the search's result).
    Without columns_auto: nothing (the config's columns). Changes cfg in place; returns it."""
    c = cfg["conductor"]
    if not c.get("columns_auto") or str(c.get("relays", "chain")) != "columns":
        return cfg
    key = (float(params["R_COMM"]), float(params["R_SAFE"]), float(cfg["survey_alt_m"]),
           str(c.get("column_alt_layer", "off")), float(cfg["planner"].get("spacing_margin") or 0),
           bool(c.get("columns_3d")),
           tuple(manifest["gcs"]["pose_enu"][:2]), tuple(manifest["roi"]["mission_extent_enu"]))
    found = c.get("columns_found")
    if found and tuple(found.get("key", ())) == key:
        return cfg
    g = column_geo(cfg, params, manifest)
    if not c.get("columns_3d"):
        # the conductor places relays in 2D (geometry.relay_place, Dev 1): a two-height layout
        # (neighbours ~12 m apart sideways, 24 m apart in height) must not reach it until it flies
        # columns_z; so one height here unless conductor.columns_3d is set
        g["z_alt"] = None
    r = search_columns(g)
    c["columns_x"], c["columns_y_frac"], c["columns_y_off"] = r["xs"], r["fs"], r["bs"]
    c["columns_z"] = r["zs"]                     # T11 Review 1 item 2: each relay's height
    c["columns_found"] = dict(r, key=list(key))
    return cfg


# ---------------------------------------------------------------------------------------------
# T11 Review 1 item 4a: column relays for the TWO-SORTIE mission (T7r2 / T8 agents, sortie.py)
# ---------------------------------------------------------------------------------------------
class ColumnGeo:
    """Column relays with the interface of mission.chain.Chain, so T7r2's relay agents (sortie.py
    relay_target, join_chain), the planner's routes and its checks place column relays instead of
    D50's chain:
      points(end_xy, n)  [(x, y, z)] of n relays (rank 0 = nearest the GCS) for the line's west end
                         at end_xy: the full layout (relay k at x_k, f_k x the line's y, z_k); with
                         one relay lost (n = N - 1) the search's own n - 1 layout (all hops <= 0.95
                         R_COMM, T11 Review 1 item 1); fewer: evenly on the straight line from the
                         GCS to the line's end at the work height (two losses: the turn rows come
                         in, D50's pull_in_turn, as for the chain);
      path(end_xy)       the polyline GCS -> relays -> line end (re-spacing moves along it);
      hops(end_xy, n)    3D hops GCS antenna -> relays -> the west-end surveyor."""

    def __init__(self, fence, gcs_xyz, found, alt, pads=(), pad_clear_m=30.0):
        from types import SimpleNamespace
        self.gcs = tuple(float(v) for v in gcs_xyz)
        self.alt = float(alt)
        self.pads = [tuple(p) for p in pads]
        self.pad_clear_m = float(pad_clear_m)
        self.paths = SimpleNamespace(fence=fence)
        self.full = (list(found["xs"]), list(found["fs"]), list(found["zs"]))
        lo = found.get("loss_layout")
        self.loss = (list(lo["xs"]), list(lo["fs"]), list(lo["zs"])) if lo else None
        self.n = len(self.full[0])

    def points(self, end_xy, n):
        ey = float(end_xy[1])
        for lay in (self.full, self.loss):
            if lay is not None and len(lay[0]) == n:
                return [(float(x), float(f) * ey, float(z)) for x, f, z in zip(*lay)]
        gx, gy = self.gcs[:2]
        ex, _ = float(end_xy[0]), ey
        return [(gx + (ex - gx) * (k + 1) / (n + 1), gy + (ey - gy) * (k + 1) / (n + 1), self.alt) for k in range(n)]

    def point(self, end_xy, rank, n):
        return self.points(end_xy, n)[rank]

    def path(self, end_xy):
        pts = [self.gcs[:2]] + [p[:2] for p in self.points(end_xy, self.n)] + [tuple(end_xy[:2])]
        return [tuple(p) for p in pts]

    def s_min(self, path):
        return 0.0

    def hops(self, end_xy, n):
        pts = [self.gcs] + self.points(end_xy, n) + [tuple(end_xy[:2]) + (self.alt,)]
        return [math.dist(a, b) for a, b in zip(pts, pts[1:])]


def two_sortie_columns(cfg, params, manifest):
    """The column layout for the two-sortie mission (mission.relays: columns), searched with the
    same rules as the conductor's (column_geo / search_columns). Returns the search's dict, or
    raises ValueError when no layout exists (the planner then flies D50's chain, T11-5)."""
    c = cfg["conductor"]
    key = (float(params["R_COMM"]), float(params["R_SAFE"]), float(cfg["survey_alt_m"]),
           str(c.get("column_alt_layer", "off")), float(cfg["planner"].get("spacing_margin") or 0),
           tuple(manifest["gcs"]["pose_enu"][:2]), tuple(manifest["roi"]["mission_extent_enu"]))
    m = cfg["mission"]
    hit = m.get("columns_found")
    if hit and tuple(tuple(k) if isinstance(k, list) else k for k in hit.get("key", ())) == key:
        return hit
    r = search_columns(column_geo(cfg, params, manifest))
    m["columns_found"] = dict(r, key=list(key))
    return m["columns_found"]
