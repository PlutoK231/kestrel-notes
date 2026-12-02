"""
world.py - the world's geometry, from the manifest (task T11 part B item 1; D72; Dev 2).

The organisers moved the world on 23-24 Nov (1 km forest, GCS at x = -615). Nothing in
mission.yaml may be written for one world any more: every value that has a place in the world
is derived here from the manifest (forest extent, GCS pose, pads) plus config values that are
distances FROM something (the GCS, the forest's west edge, the outermost pads) or ratios.

apply_world(cfg, manifest) returns a copy of cfg with the derived keys filled in:

    world.*                     forest_x / forest_y (extent), gcs_xy, apron_x (rear, front), pads_y
    geofence.polygon            the organisers' corridor (D48 c): forest + the +-strip_half_width_m
                                strip from the apron's rear edge to the forest
    geofence.v.gcs_x / edge_x   the D55 V starts at the GCS and widens to the forest's west edge
    geofence.rectangle          D72 (owner): the whole rectangle apron rear ... forest east, forest
                                south ... north. Used when geofence.area is "rectangle"
    swaps.west_zone_x           forest west edge + swaps.west_zone_dx_m (T9's rider leaves the line)
    swaps.corridor_x            forest west edge + swaps.corridor_dx_m (the corridor point at the exit)
    conductor.fixes             GCS + conductor.fixes_from_gcs (hold fixes, design 4.3)
    conductor.columns_x         GCS x + conductor.columns_dx_from_gcs (or the search, columns.py)
    t3_demo.square_centre       GCS + t3_demo.square_from_gcs
    t6a_small.extent_override   forest west edge + t6a_small.extent_from_forest

It is idempotent (it only reads the relative keys), so calling it twice, or again with the
real manifest at the start of a mission, is safe. load_config() applies it with the kit's current
world (world.default_manifest, a manifest written by the kit's own code), so tools and tests are
deterministic; mission/run.py applies it again with the simulator's real manifest.
"""
import copy
import json
import os


def load_manifest_file(path):
    from mission.settings import repo_path
    with open(repo_path(path)) as f:
        return json.load(f)


def world_numbers(manifest, cfg):
    """The world's own numbers from a manifest: forest extent, GCS, pads and the apron."""
    xmin, xmax, ymin, ymax = (float(v) for v in manifest["roi"]["mission_extent_enu"])
    gx, gy = (float(v) for v in manifest["gcs"]["pose_enu"][:2])
    w = (cfg.get("world") or {})
    edge = float(w.get("apron_edge_m", 6.0))
    from mission.mission_plan import _kit_grid
    pads = _kit_grid(manifest) + [tuple(float(c) for c in v["spawn"]["enu"][:2]) for v in manifest.get("vehicles", [])]
    px = [p[0] for p in pads]
    py = [p[1] for p in pads]
    return dict(forest_x=[xmin, xmax], forest_y=[ymin, ymax], gcs_xy=[gx, gy],
                apron_x=[min(px) - edge, max(px) + edge], apron_y=[min(py) - edge, max(py) + edge],
                pads=len(set(pads)))


def apply_world(cfg, manifest):
    """A copy of cfg with every world-dependent key derived from `manifest` (dict or path)."""
    if isinstance(manifest, str):
        manifest = load_manifest_file(manifest)
    cfg = copy.deepcopy(cfg)
    wn = world_numbers(manifest, cfg)
    (fx0, fx1), (fy0, fy1), (gx, gy) = wn["forest_x"], wn["forest_y"], wn["gcs_xy"]
    rear = wn["apron_x"][0]
    cfg.setdefault("world", {}).update(wn)
    g = cfg["geofence"]
    hw = float(g.get("strip_half_width_m", 21.0))
    # the organisers' corridor (D48 c): the strip from the apron's rear to the forest, + the forest
    g["polygon"] = [[rear, -hw], [fx0, -hw], [fx0, fy0], [fx1, fy0], [fx1, fy1], [fx0, fy1], [fx0, hw], [rear, hw]]
    # the V's widths as the config gives them (kept, so applying again, e.g. with geofence.area
    # changed, starts from the config's values and not from T11-7's rectangle widths below)
    g.setdefault("v_config", dict(g.get("v") or {}))
    g["v"] = dict(g["v_config"], gcs_x=gx, edge_x=fx0)
    if cfg.get("conductor") is not None:
        cc = cfg["conductor"]
        cc.setdefault("v_edge_half_width_config", cc.get("v_edge_half_width_m"))
        if cc["v_edge_half_width_config"] is not None:
            cc["v_edge_half_width_m"] = cc["v_edge_half_width_config"]
    # D72 (owner): the whole rectangle, apron included
    g["rectangle"] = [[rear, fy0], [fx1, fy0], [fx1, fy1], [rear, fy1]]
    if g.get("area") == "rectangle" and abs(fy0 + fy1) < 1e-6:
        # T11-7: code that reads the D55 V's numbers (T9's builders, the conductor's vectorised
        # inside test) sees the rectangle as a "V" whose two half widths are the forest's half
        # width: inside that V = inside the rectangle (the corridor's x runs from the apron's rear)
        g["v"] = dict(g["v"], gcs_half_width_m=fy1, edge_half_width_m=fy1)
        if cfg.get("conductor") is not None:
            cfg["conductor"]["v_edge_half_width_m"] = fy1
    m = cfg.get("mission")
    if m is not None:
        # T11-14: wider transit tracks when the fence is the rectangle (kept: the corridor's value)
        m.setdefault("track_m_config", m.get("track_m"))
        m["track_m"] = m["track_m_config"]
        if g.get("area") == "rectangle" and m.get("track_m_rectangle") is not None:
            m["track_m"] = float(m["track_m_rectangle"])
    s = cfg.get("swaps")
    if s is not None:
        s["west_zone_x"] = fx0 + float(s.get("west_zone_dx_m", 12.0))
        s["corridor_x"] = fx0 + float(s.get("corridor_dx_m", -8.0))
    c = cfg.get("conductor")
    if c is not None:
        if c.get("fixes_from_gcs") is not None:
            c["fixes"] = [[gx + float(dx), gy + float(dy)] for dx, dy in c["fixes_from_gcs"]]
        if isinstance(c.get("columns_dx_from_gcs"), list):
            c["columns_x"] = [gx + float(dx) for dx in c["columns_dx_from_gcs"]]
    t3 = cfg.get("t3_demo")
    if t3 is not None and t3.get("square_from_gcs") is not None:
        dx, dy = t3["square_from_gcs"]
        t3["square_centre"] = [gx + float(dx), gy + float(dy)]
    t6 = cfg.get("t6a_small")
    if t6 is not None and t6.get("extent_from_forest") is not None:
        a, b, y0, y1 = (float(v) for v in t6["extent_from_forest"])
        t6["extent_override"] = [fx0 + a, fx0 + b, y0, y1]
    cfg["world"]["applied"] = manifest.get("gcs", {}).get("pose_enu", [None])[0]
    return cfg


def default_manifest(cfg):
    """world.default_manifest (the kit's current world), for tools and tests. Never the
    simulator's /tmp manifest: a stale one from an older world may lie there."""
    from mission.settings import repo_path
    # UAVX_WORLD_MANIFEST: another default world (mission/tests/conftest.py runs the tests written
    # for the 500 m world, T6-T10, in that world; T11's tests name the 1 km manifest themselves)
    p = os.environ.get("UAVX_WORLD_MANIFEST") or (cfg.get("world") or {}).get("default_manifest")
    if p and os.path.exists(repo_path(p)):
        return load_manifest_file(p)
    return None


def forest_west_x(cfg):
    """The forest's west edge (x), for code that used to say -250."""
    w = cfg.get("world") or {}
    if "forest_x" in w:
        return float(w["forest_x"][0])
    return float(cfg["geofence"]["v"]["edge_x"])


# ---------------------------------------------------------------------------------------------
# T11 part B item 4: the three heights
# ---------------------------------------------------------------------------------------------
def layer_heights(cfg):
    """(work, out, home) from cfg["layers"]: OUT is the lower transit layer, HOME the higher."""
    L = cfg["layers"]
    lo, hi = sorted(float(z) for z in L["transit_m"])
    if L.get("out_is_high"):
        # T12-9 (Dev 1, the conductor in the 1 km world): spares go OUT on the higher layer and come
        # DOWN to the work height (what T9's builders and the conductor's waits "above" were built
        # for); tired drones go HOME on the lower one
        return float(L["work_m"]), hi, lo
    return float(L["work_m"]), lo, hi


def check_layers(cfg, params):
    """Problems with the three heights (empty list = fine): each pair >= R_SAFE + layers.margin_m
    apart, the lowest >= layers.min_m, the highest <= geofence.z_max. R_SAFE from params.yaml."""
    L = cfg.get("layers")
    if not L:
        return []
    work, out, home = layer_heights(cfg)
    need = float(params["R_SAFE"]) + float(L.get("margin_m", 4.0))
    z = {"work": work, "OUT": out, "HOME": home}
    bad = []
    names = list(z)
    for i in range(3):
        for j in range(i + 1, 3):
            gap = abs(z[names[i]] - z[names[j]])
            if gap < need - 1e-9:
                bad.append(f"layers {names[i]} {z[names[i]]:g} m and {names[j]} {z[names[j]]:g} m are {gap:g} m apart "
                           f"(< R_SAFE + margin {need:g} m)")
    if min(z.values()) < float(L.get("min_m", 12.0)):
        bad.append(f"lowest layer {min(z.values()):g} m < {float(L.get('min_m', 12.0)):g} m (trees)")
    zmax = float(cfg["geofence"]["z_max"])
    if max(z.values()) > zmax:
        bad.append(f"highest layer {max(z.values()):g} m > z_max {zmax:g} m")
    return bad


def apply_layers(cfg):
    """Write the three heights over the old keys (survey_alt_m, transit_out_alt_m,
    transit_back_alt_m, swaps.layers_m, mission.recall_alt_m / gate_wait_alt_m). In place."""
    if not cfg.get("layers"):
        return cfg
    work, out, home = layer_heights(cfg)
    cfg["survey_alt_m"], cfg["transit_out_alt_m"], cfg["transit_back_alt_m"] = work, out, home
    if cfg.get("swaps") is not None:
        cfg["swaps"]["layers_m"] = [out, home]
    m = cfg.get("mission") or {}
    if "recall_alt_m" in m:
        m["recall_alt_m"] = out
    if "gate_wait_alt_m" in m:
        m["gate_wait_alt_m"] = home
    return cfg
