"""T12 Review 5: the 4K camera mission's package. No simulator."""
import yaml

from mission.detect import threshold_windows
from mission.settings import load_config, repo_path


def test_windows_at_the_shipped_camera_are_unchanged():
    d = load_config()["detect"]
    assert threshold_windows(d, 640) == threshold_windows(d) == (3, 23, 10)


def test_windows_at_4k_are_the_ones_the_4k_flights_used():
    assert threshold_windows(load_config()["detect"], 3840) == (19, 139, 60)


def test_already_scaled_settings_are_not_scaled_twice():
    d = dict(load_config()["detect"], thresh_win_min=19, thresh_win_max=139, thresh_win_step=60, thresh_ref_width_px=3840)
    assert threshold_windows(d, 3840) == (19, 139, 60)


def test_the_camera_scenario_has_11_4k_and_7_camera_free_drones():
    sc = yaml.safe_load(open(repo_path("mission/scenarios/t12_two_sortie_cam4k.yaml")))
    t = [e["type"] for e in sc["fleet"]]
    assert len(t) == 18 and t.count("iris_gimbal_4k") == 11 and t.count("lab_iris_gimbal_nocam") == 7


def test_the_packages_own_command_flies_the_camera_scenario():
    assert 'SCEN="mission/scenarios/t12_two_sortie_cam4k.yaml"' in open(repo_path("tools/demo.sh")).read()


def test_plan_fleet_at_the_defaults_is_the_shipped_camera_scenario(tmp_path):
    """T12 package (Dev 2): tools/t12/plan_fleet.py, which demo.sh uses when test/params.yaml needs
    another fleet, gives exactly the checked camera scenario at the default values."""
    import os
    import subprocess
    import sys
    import yaml
    out = tmp_path / "f.yaml"
    env = {k: v for k, v in os.environ.items() if k != "UAVX_WORLD_MANIFEST"}   # the shipped world, not the tests' pin
    subprocess.run([sys.executable, repo_path("tools/t12/plan_fleet.py"), str(out)], check=True,
                   capture_output=True, cwd=repo_path("."), env=env)
    ship = yaml.safe_load(open(repo_path("mission/scenarios/t12_two_sortie_cam4k.yaml")))["fleet"]
    assert yaml.safe_load(open(out))["fleet"] == ship
