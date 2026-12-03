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


def test_post_deadline_4k_planning_sees_the_north_and_south_edges():
    """POST-DEADLINE FIX (3 Dec 2026): demo.sh plans the turn points for the 4K image whenever the
    scenario flies 4K cameras. With the default 640 x 480 planning the line turned at y = 444.1 and the
    4K camera saw only to 487.9 (a marker 8 m inside the north edge was never seen in a camera run).
    Here: the 4K-planned turn lets a whole plate be seen at the edge, and the plan keeps its fleet.
    Run in its own process with the 1 km world of camera run B (these tests pin the 500 m world)."""
    import math, os, subprocess, sys
    assert "planner.image_w_px=3840" in open(repo_path("tools/demo.sh")).read()
    env = {k: v for k, v in os.environ.items() if not k.startswith("UAVX_")}
    code = ("import json\n"
            "from mission.run import apply_overrides\n"
            "from mission.settings import load_config, load_params, repo_path\n"
            "from mission.fleet import load_manifest\n"
            "from mission.world import apply_world\n"
            "from mission.mission_plan import plan_mission\n"
            "man = load_manifest(repo_path('evidence/camera_run_B_613/manifest.json'))\n"
            "for sets in ([], ['planner.image_w_px=3840', 'planner.image_h_px=2160']):\n"
            "    c = apply_world(apply_overrides(load_config(), sets), man)\n"
            "    i = plan_mission(c, load_params(c['params_file']), man, c['mission']['extent_override']).info\n"
            "    print('RESULT', json.dumps([i['y_turn_m'], i['surveyors'], i['relays'], c['layers']['work_m'],\n"
            "          c['camera_hfov_rad'], c['planner']['edge_see_m']]))\n")
    out = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True, check=True,
                         cwd=repo_path(".")).stdout
    import json
    old, new = [json.loads(ln.split(" ", 1)[1]) for ln in out.splitlines() if ln.startswith("RESULT")]
    ahead = new[3] * math.tan(new[4] / 2.0) * 2160.0 / 3840.0       # what the 4K image sees ahead
    assert old[0] + ahead < 491.8                                    # old plan: the flown marker unseen
    assert new[0] + ahead >= 500.0 + new[5] - 1e-6                   # new plan: the edge is seen
    assert new[1:3] == old[1:3]                                      # same surveyors and relays
