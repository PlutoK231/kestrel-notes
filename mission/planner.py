"""
planner.py - formation formulas (SPEC section 4). Pure functions: no simulator,
no network, unit-tested in mission/tests/test_planner.py.

Task T4 uses sections 4.1-4.3: camera footprint, surveyor lanes (positions and
spacing), turn points and pass time. Every input comes from the manifest
(search area), test/params.yaml (R_COMM, R_SAFE) or mission.yaml; nothing is
typed in here.

All distances in metres, times in seconds, ENU frame (x east, y north).
"""

import math
from dataclasses import dataclass


# ---------------------------------------------------------------------------
# 4.1 Camera footprint (camera pointing straight down)
# ---------------------------------------------------------------------------
def footprint(altitude_m, hfov_rad, image_w_px, image_h_px):
    """Ground size of one camera image at this height.

    Returns (W, Lf): W across the image's width (east-west when the drone faces
    north), Lf along its height (north-south). W = 2 h tan(HFOV/2); the pixels
    are square, so Lf = W * height / width.
    """
    w = 2.0 * altitude_m * math.tan(hfov_rad / 2.0)
    return w, w * image_h_px / image_w_px


def focal_px(hfov_rad, image_w_px):
    """Pinhole focal length in pixels: fx = (width/2) / tan(HFOV/2). 205.5 px for the kit camera."""
    return (image_w_px / 2.0) / math.tan(hfov_rad / 2.0)


# ---------------------------------------------------------------------------
# 4.2 Surveyor lanes
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class LanePlan:
    xs: tuple            # lane x positions, west to east
    spacing: float       # distance between neighbouring lanes
    width: float         # W, footprint across the lane
    length: float        # Lf, footprint along the lane
    y_turn: float        # lanes run between -y_turn and +y_turn (section 4.3)


class PlanError(ValueError):
    """The planner refuses to produce something unsafe or impossible."""


def plan_lanes(extent, altitude_m, hfov_rad, image_w_px, image_h_px,
               edge_see_m, strip_overlap_m, hop_margin, r_comm, r_safe, safety_extra_m):
    """Lane positions for a full-width line of surveyors (SPEC 4.2 and 4.3).

    extent = (xmin, xmax, ymin, ymax), the manifest's roi.mission_extent_enu.
    """
    xmin, xmax, ymin, ymax = extent
    w, lf = footprint(altitude_m, hfov_rad, image_w_px, image_h_px)
    x_near = xmin - edge_see_m + w / 2.0              # west lane: camera sees e past the edge
    x_far = xmax + edge_see_m - w / 2.0               # east lane
    s_max = min(w - strip_overlap_m, hop_margin * r_comm)   # strips overlap; neighbours in radio range
    if s_max <= 0:
        raise PlanError(f"no usable lane spacing (s_max {s_max:.1f} m)")
    if x_far <= x_near:                               # one lane already covers the width
        xs, s = ((xmin + xmax) / 2.0,), 0.0
    else:
        n = math.ceil((x_far - x_near) / s_max - 1e-9) + 1
        s = (x_far - x_near) / (n - 1)
        xs = tuple(x_near + i * s for i in range(n))
    if len(xs) > 1 and s < r_safe + safety_extra_m:
        raise PlanError(f"lane spacing {s:.1f} m is below R_SAFE + {safety_extra_m:g} m")
    y_turn = ymax + edge_see_m - lf / 2.0
    # The turn points are symmetric, so the extent must be centred in y.
    if abs((ymin + ymax) / 2.0) > 1e-6:
        raise PlanError("the sweep assumes the search area is centred on y = 0")
    return LanePlan(xs=xs, spacing=s, width=w, length=lf, y_turn=y_turn)


# ---------------------------------------------------------------------------
# 4.3 Pass time
# ---------------------------------------------------------------------------
def move_time(distance_m, speed_mps, accel_mps2):
    """Time for a straight move from rest to rest with speed limit v and
    acceleration a (trapezoid, or triangle when too short to reach v)."""
    d, v, a = abs(distance_m), speed_mps, accel_mps2
    if d >= v * v / a:
        return d / v + v / a          # = (d - v^2/a)/v + 2v/a, SPEC 4.3
    return 2.0 * math.sqrt(d / a)


def pass_time(y_turn, speed_mps, accel_mps2):
    """One lane pass from -y_turn to +y_turn (49.8 s at the defaults)."""
    return move_time(2.0 * y_turn, speed_mps, accel_mps2)


# ---------------------------------------------------------------------------
# 4.4 Relay chain (task T5)
# ---------------------------------------------------------------------------
def relay_points(gcs_xyz, near_xy, n_relays, altitude_m):
    """Relay k (1..n) sits at fraction k/(n+1) of the way from the GCS antenna to the
    westmost surveyor, horizontally, at the work altitude (SPEC 4.4 / 9)."""
    gx, gy, _gz = gcs_xyz
    px, py = near_xy
    return [(gx + k / (n_relays + 1) * (px - gx), gy + k / (n_relays + 1) * (py - gy), altitude_m)
            for k in range(1, n_relays + 1)]


def chain_hops(gcs_xyz, near_x, y, n_relays, altitude_m):
    """3D lengths of every hop GCS -> relay 1 -> ... -> westmost surveyor, with that
    surveyor at (near_x, y, altitude_m)."""
    pts = [tuple(gcs_xyz)] + relay_points(gcs_xyz, (near_x, y), n_relays, altitude_m) \
        + [(near_x, y, altitude_m)]
    return [math.dist(a, b) for a, b in zip(pts, pts[1:])]


def relay_count(gcs_xyz, near_x, y_turn, altitude_m, hop_margin, r_comm, max_relays=20):
    """SPEC 4.4: the smallest number of relays that keeps every hop <= hop_margin * R_COMM
    over the whole sweep (the longest hops are at the turn points)."""
    limit = hop_margin * r_comm
    for n in range(max_relays + 1):
        if max(max(chain_hops(gcs_xyz, near_x, y, n, altitude_m)) for y in (-y_turn, 0.0, y_turn)) <= limit:
            return n
    raise PlanError(f"more than {max_relays} relays needed")
