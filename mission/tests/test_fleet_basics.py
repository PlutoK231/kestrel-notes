"""
Unit tests for the flight library's pure parts (no simulator needed).
Run inside the container, from /workspace:   python3 -m pytest mission/tests
"""

import json
import math
import os

import pytest

from mission.fleet import (enu_to_ned, heading_from_yaw_rad, ned_to_enu, parse_manifest,
                           yaw_rad_from_heading)
from mission.safety import CorridorFence, Geofence, fence_from_config
from mission.settings import load_config, load_params

HERE = os.path.dirname(os.path.abspath(__file__))
FIXTURE = os.path.join(HERE, "fixtures", "manifest_4drones.json")


# ----- ENU <-> NED ----------------------------------------------------------
def test_ned_to_enu_pad_example():
    # Measured in T3: drone 0 on its pad reports NED (-15, -356, -0.19);
    # the manifest says its pad is at ENU (-356, -15, 0.19).
    assert ned_to_enu(-15.0, -356.0, -0.19) == (-356.0, -15.0, 0.19)


def test_enu_to_ned_axes():
    assert enu_to_ned(1.0, 0.0, 0.0) == (0.0, 1.0, -0.0)   # east -> NED east
    assert enu_to_ned(0.0, 1.0, 0.0) == (1.0, 0.0, -0.0)   # north -> NED north
    assert enu_to_ned(0.0, 0.0, 20.0) == (0.0, 0.0, -20.0)  # up -> negative down


@pytest.mark.parametrize("p", [(0, 0, 0), (-300.5, 49.2, 20), (12.0, -250.0, 70.0)])
def test_round_trip(p):
    assert ned_to_enu(*enu_to_ned(*p)) == pytest.approx(p)
    assert enu_to_ned(*ned_to_enu(*p)) == pytest.approx(p)


@pytest.mark.parametrize("heading", [0, 45, 90, 179, 181, 270, 359])
def test_heading_round_trip(heading):
    assert heading_from_yaw_rad(yaw_rad_from_heading(heading)) == pytest.approx(heading)


def test_heading_values():
    assert yaw_rad_from_heading(90) == pytest.approx(math.pi / 2)    # east
    assert yaw_rad_from_heading(270) == pytest.approx(-math.pi / 2)  # west, kept in -pi..pi
    assert heading_from_yaw_rad(-math.pi / 2) == pytest.approx(270)


# ----- manifest -------------------------------------------------------------
def test_manifest_parsing():
    with open(FIXTURE) as f:
        vehicles = parse_manifest(json.load(f))
    assert [v.name for v in vehicles] == [f"ardupilot_iris_gimbal_{i}" for i in range(4)]
    assert [v.sysid for v in vehicles] == [1, 2, 3, 4]
    v0 = vehicles[0]
    assert v0.endpoint == "tcp:127.0.0.1:5760"
    assert v0.spawn_enu == pytest.approx((-356.0, -15.0, 0.195))
    assert v0.camera_topic == "/ardupilot_iris_gimbal_0/gimbal_cam/image_raw"
    # Spawn yaw 0.042 rad (ENU, from east) is a heading of about 87.6 degrees.
    assert v0.spawn_heading_deg == pytest.approx(90 - math.degrees(0.04210992338048885))
    # Pads are 6 m apart, all distinct.
    pads = [v.spawn_enu[:2] for v in vehicles]
    assert len(set(pads)) == 4


def test_manifest_without_vehicles_is_an_error():
    with pytest.raises(ValueError):
        parse_manifest({"vehicles": []})


# ----- geofence --------------------------------------------------------------
FENCE = Geofence(x_min=-380, x_max=265, y_min=-265, y_max=265, z_max=80)


@pytest.mark.parametrize("p", [(-356, -15, 0.2), (0, 0, 20), (-380, 265, 80), (265, -265, 0)])
def test_inside_fence(p):
    assert FENCE.contains(*p)
    assert FENCE.violation(*p) is None


@pytest.mark.parametrize("p,side", [((-381, 0, 20), "x"), ((266, 0, 20), "x"),
                                     ((0, -266, 20), "y"), ((0, 266, 20), "y"),
                                     ((0, 0, 80.5), "z")])
def test_outside_fence(p, side):
    assert not FENCE.contains(*p)
    assert FENCE.violation(*p).startswith("outside geofence: " + side)


def test_fence_from_config_matches_spec():
    # T7r2: the mission's fence is now the organisers' D48 c polygon (forest x, y -250 ... 250
    # plus the strip x -380 ... -250, y -21 ... 21), z <= 80. The box class above is kept and
    # still tested, but the config no longer describes a box (SPEC 11's box was ruled out).
    fence = fence_from_config(load_config())
    assert fence == CorridorFence([(-380, -21), (-250, -21), (-250, -250), (250, -250), (250, 250),
                                   (-250, 250), (-250, 21), (-380, 21)], 80, 5)
    for p in [(-356, -15, 0.2), (0, 0, 20), (-380, 21, 80), (250, -250, 0), (-300, 0, 45)]:
        assert fence.contains(*p), p
    for p in [(-381, 0, 20), (251, 0, 20), (0, -251, 20), (-300, 22, 20), (-260, 30, 20), (0, 0, 80.5)]:
        assert not fence.contains(*p), p


# ----- settings ---------------------------------------------------------------
def test_params_are_read_from_params_yaml():
    params = load_params(load_config()["params_file"])
    assert set(params) == {"R_SAFE", "R_COMM", "T_MAX_BATTERY"}
    assert params["R_COMM"] == 100   # changed from 50 in T3 (FAQ Q13)
