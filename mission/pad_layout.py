"""
pad_layout.py - the landing pads: where they are, which layouts are allowed, and the largest one (T12 Rev 2, D74).

The organisers' kit has 24 pads (4 x 6, 6 m apart) written into it; D74 lets us have more. Everything
that needs "all pads, also the empty ones" asks grid(manifest): the layout named by `use` in
mission/config/pads.yaml (or UAVX_PADS). With no setting it is the shipped grid, so nothing changes.

Pad rules (T12 Rev 2 item 2), checked by problems() for given R_SAFE / R_COMM (test/params.yaml):
  fence    every pad at least fence_m inside the fence rectangle and outside the forest, and no pad
           further west than the shipped rear row (it would move the fence, which is drawn from the
           outermost pads: mission/world.py);
  radio    every pad within radio_frac x R_COMM of the GCS antenna (3D, pad on the ground): an airborne
           drone must have radio from its first second. THIS IS FOR THE FIRST SECOND ONLY: a drone
           that climbs over a pad far from the GCS leaves that range (radio_at_height() says where);
  sep      pads may stand closer than R_SAFE + margin; together_max() says how many of them can be
           in use (a lift or a landing) at the same moment with every pair R_SAFE + margin apart.

  python -m mission.pad_layout                       the largest layout for the parameters of test/params.yaml
  python -m mission.pad_layout --r-safe 20 --r-comm 75
  python -m mission.pad_layout --manifest 32 OUT.json  the manifest fixture: N drones on the chosen layout
"""
import argparse
import copy
import json
import math
import os

import yaml

from mission.settings import load_params, repo_path

PADS_FILE = "mission/config/pads.yaml"
SHIPPED = dict(rows=4, cols=6, spacing_m=6.0, apron_x_m=0.0, apron_y_m=0.0)
RADIO_FRAC = 0.85             # T12 Rev 2: every pad within this x R_COMM of the antenna
ANTENNA_Z = 2.0               # SPEC 4.4 (assumption): the GCS antenna's height, m
REAR_DX = -9.0                # the shipped rear row, from the GCS: no pad further west (the fence)
FOREST_CLEAR_M = 6.0          # no pad closer than this to the forest's west edge (apron half-margin)


def layout(name=None):
    """The chosen layout: {rows, cols, spacing_m, apron_x_m, apron_y_m}."""
    p = repo_path(PADS_FILE)
    doc = yaml.safe_load(open(p)) if os.path.exists(p) else {}
    max_pads = int((doc or {}).get("max_pads", 30))
    name = name or os.environ.get("UAVX_PADS") or (doc or {}).get("use", "shipped")
    layouts = (doc or {}).get("layouts", {})
    if name != "shipped" and name not in layouts:
        raise ValueError(f"pad layout {name!r} is not in {PADS_FILE}: {sorted(layouts)}")
    lay = dict(SHIPPED, **(layouts.get(name) or {}))
    if int(lay["rows"]) * int(lay["cols"]) > max_pads:
        raise ValueError(f"pad layout {name!r} has {int(lay['rows']) * int(lay['cols'])} pads, the limit is {max_pads} (D77)")
    return lay


def slots(gcs_xy, lay=None):
    """Every pad (x, y), row 0 nearest the forest, left to right (the same order as the kit's
    SiteLayout.pad_slots, so drone i of 'uavsim up' stands on slots()[i])."""
    L = lay or layout()
    gx, gy = gcs_xy[0] + float(L["apron_x_m"]), gcs_xy[1] + float(L["apron_y_m"])
    rows, cols, sp = int(L["rows"]), int(L["cols"]), float(L["spacing_m"])
    return [(gx + (rows - 1 - r) * sp - (rows - 1) * sp / 2.0, gy + (c - (cols - 1) / 2.0) * sp)
            for r in range(rows) for c in range(cols)]


def grid(manifest, lay=None):
    """Every pad of the layout in use, for a manifest (its GCS position)."""
    return slots(tuple(float(v) for v in manifest["gcs"]["pose_enu"][:2]), lay)


def problems(manifest, r_safe, r_comm, lay=None, forest_west=None):
    """The broken pad rules (empty list = allowed)."""
    gx, gy = (float(v) for v in manifest["gcs"]["pose_enu"][:2])
    fw = float(manifest["roi"]["mission_extent_enu"][0]) if forest_west is None else forest_west
    out = []
    for x, y in grid(manifest, lay):
        if x < gx + REAR_DX - 1e-6:
            out.append(f"pad ({x:.0f}, {y:.0f}) is west of the shipped rear row")
        if x > fw - FOREST_CLEAR_M:
            out.append(f"pad ({x:.0f}, {y:.0f}) is in or against the forest")
        d = math.dist((x, y, 0.0), (gx, gy, ANTENNA_Z))
        if d > RADIO_FRAC * r_comm:
            out.append(f"pad ({x:.0f}, {y:.0f}) is {d:.1f} m from the antenna, limit {RADIO_FRAC * r_comm:.1f}")
    return out


def together_max(lay, sep):
    """How many pads of this grid can be in use at one moment, every pair >= sep apart (the
    every-k-th-row, every-k-th-column subset: a certain lower bound; exact_at_once() is the real number)."""
    k = max(1, math.ceil(sep / float(lay["spacing_m"]) - 1e-9))
    return math.ceil(lay["rows"] / k) * math.ceil(lay["cols"] / k)


def exact_at_once(lay, sep, gcs_xy=(0.0, 0.0)):
    """The largest set of this layout's pads with every pair >= sep apart (exact; for <= 30 pads)."""
    pts = slots(gcs_xy, lay)
    ok = [[math.dist(a, b) >= sep - 1e-6 for b in pts] for a in pts]
    best = 0

    def rec(cand, k):
        nonlocal best
        if k + len(cand) <= best:
            return
        if not cand:
            best = k
            return
        i = cand[0]
        rec([j for j in cand[1:] if ok[i][j]], k + 1)
        rec(cand[1:], k)
    rec(list(range(len(pts))), 0)
    return best


def radio_at_height(manifest, r_comm, z, lay=None, frac=0.95):
    """Pads (of the layout) from which a drone at height z over the pad still reaches the antenna
    within frac x R_COMM."""
    gx, gy = (float(v) for v in manifest["gcs"]["pose_enu"][:2])
    return sum(1 for x, y in grid(manifest, lay)
               if math.dist((x, y, z), (gx, gy, ANTENNA_Z)) <= frac * r_comm)


def largest(manifest, r_safe, r_comm, spacing, min_spacing=None):
    """The rectangular grid with the most pads that passes every rule at this spacing (its rear row on
    the shipped rear row, centred north-south on the GCS)."""
    best = None
    for rows in range(1, 20):
        for cols in range(1, 40):
            lay = dict(rows=rows, cols=cols, spacing_m=float(spacing),
                       apron_x_m=REAR_DX + (rows - 1) * spacing / 2.0, apron_y_m=0.0)
            if not problems(manifest, r_safe, r_comm, lay) and (best is None or rows * cols > best["rows"] * best["cols"]):
                best = lay
    return best


def report(manifest, r_safe, r_comm, margin):
    sep = r_safe + margin
    print(f"R_SAFE {r_safe:g} + margin {margin:g} = {sep:g} m; R_COMM {r_comm:g} m (pads within {RADIO_FRAC * r_comm:.1f} m of the antenna)")
    print(" spacing  grid     pads  in use at once  at 50 m height still in radio (0.95 R_COMM)")
    for sp in (6, 8, 10, 12, 16, sep):
        L = largest(manifest, r_safe, r_comm, sp)
        if not L:
            print(f"  {sp:4.0f} m  none")
            continue
        n = L["rows"] * L["cols"]
        print(f"  {sp:4.0f} m  {L['rows']}x{L['cols']:<4}  {n:4d}  {together_max(L, sep):8d}        {radio_at_height(manifest, r_comm, 50.0, L)} of {n}"
              f"   (apron_x_m {L['apron_x_m']:g})")


def manifest_for(n, manifest, lay=None):
    """The kit's 4-drone manifest grown to n drones on the pads (a fixture for fake-autopilot runs)."""
    m = copy.deepcopy(manifest)
    v0, pads = m["vehicles"][0], grid(m, lay)
    if n > len(pads):
        raise ValueError(f"{n} drones, {len(pads)} pads")
    m["vehicles"] = []
    for i in range(n):
        v = copy.deepcopy(v0)
        v["name"], v["sysid"] = f"ardupilot_iris_gimbal_{i}", i + 1
        v["spawn"]["enu"][0], v["spawn"]["enu"][1] = pads[i]
        m["vehicles"].append(v)
    return m


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--r-safe", type=float)
    ap.add_argument("--r-comm", type=float)
    ap.add_argument("--manifest", nargs=2, metavar=("N", "OUT"))
    a = ap.parse_args()
    base = json.load(open(repo_path(os.environ.get("UAVX_WORLD_MANIFEST", "mission/tests/fixtures/manifest_4drones_1km.json"))))
    if a.manifest:
        json.dump(manifest_for(int(a.manifest[0]), base), open(a.manifest[1], "w"), indent=1)
        print("wrote", a.manifest[1])
    else:
        p = load_params("test/params.yaml")
        report(base, a.r_safe or p["R_SAFE"], a.r_comm or p["R_COMM"], 4.0)
