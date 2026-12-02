"""T11 part B (Dev 2): the 1 km world (D72).

  item 1  the world's geometry comes from the manifest; the planner runs on both manifests and
          nothing it plans is outside the fence;
  item 2  D72's rectangle fence (apron included) behind geofence.area; the corridor kept;
  item 3  the column-relay search: hops <= 0.95 R_COMM, pairs >= R_SAFE + margin, for every line
          position, from test/params.yaml (R_COMM-agnostic);
  item 4  the three heights, checked against R_SAFE;
  item 6  LOGGING.md: a report carries the marker image and its relays in order; comms required.
"""
import copy
import json
import os

import numpy as np
import pytest

from mission.settings import load_config as _load_config, load_params
from mission.tools.t6a_dry_run import MANIFEST_1KM, MANIFEST_500M, kit_manifest


def load_config(*a, **k):
    """T12-9: these tests measure the 1 km world at T11's 30 m work height (layers 54 / 78) and
    T11's launch (transit tracks track_m, OUT raised to HOME by T11-12); mission.yaml now plans
    50 m (Dev 1's recommendation) and T12-8's launch tracks. Their numbers stay as measured."""
    cfg = _load_config(*a, **k)
    if "layers" in cfg:
        from mission.world import apply_layers
        cfg["layers"].update(work_m=30, transit_m=[54, 78])
        apply_layers(cfg)
    cfg["mission"]["launch_track_m"] = None
    return cfg

PARAMS = load_params("test/params.yaml")


def cfg_for(manifest_path, mode="conductor", area=None):
    cfg = load_config(manifest=manifest_path)
    if area:
        cfg["geofence"]["area"] = area
        from mission.world import apply_world
        cfg = apply_world(cfg, manifest_path)
    cfg["mission"]["mode"] = mode
    return cfg


def test_world_numbers_come_from_the_manifest():
    c1 = load_config(manifest=MANIFEST_1KM)
    c5 = load_config(manifest=MANIFEST_500M)
    assert c1["world"]["forest_x"] == [-500.0, 500.0] and c1["world"]["gcs_xy"] == [-615.0, 0.0]
    assert c1["world"]["apron_x"][0] == -630.0                        # the apron's rear (kit: -630)
    assert c1["geofence"]["rectangle"] == [[-630.0, -500.0], [500.0, -500.0], [500.0, 500.0], [-630.0, 500.0]]
    # the 500 m world's old typed numbers come back from its manifest
    assert c5["geofence"]["polygon"][0] == [-380.0, -21.0] and c5["geofence"]["polygon"][1] == [-250.0, -21.0]
    assert c5["swaps"]["west_zone_x"] == -238.0 and c5["swaps"]["corridor_x"] == -258.0
    assert c5["conductor"]["fixes"][0] == [-335.0, -15.0] and c5["conductor"]["columns_x"] == [-310.0, -278.0, -247.0]
    assert c5["t6a_small"]["extent_override"] == [-250.0, -140.0, -60.0, 60.0]
    # nothing in mission.yaml is written for one world: no key there holds -365 / -615 / -250 / -500
    import yaml
    from mission.settings import DEFAULT_CONFIG
    raw = yaml.safe_load(open(DEFAULT_CONFIG))
    flat = json.dumps({k: v for k, v in raw.items() if k not in ("world",)})
    for bad in ("-365", "-615", "-250", "-500", "-380", "-630"):
        assert bad not in flat, bad


@pytest.mark.parametrize("man", [MANIFEST_500M, MANIFEST_1KM])
def test_the_planner_runs_on_both_manifests_and_plans_nothing_outside(man):
    from mission.mission_plan import out_route, plan_mission, working_point
    from mission.safety import fence_from_config
    cfg = cfg_for(man)
    manifest = kit_manifest(24, man)
    if man == MANIFEST_1KM:
        # T11 Review 1: with the 85 m rule the conductor (relays in 2D) has no relay layout at 30 m:
        # no one-height columns, and D50's chain puts two relays 20.1 m apart -> refused
        from mission.planner import PlanError
        with pytest.raises(PlanError, match="relay distance"):
            plan_mission(copy.deepcopy(cfg), PARAMS, manifest)
        cfg["conductor"]["columns_3d"] = True          # the two-height columns (when the conductor flies z)
    plan = plan_mission(cfg, PARAMS, manifest)
    fence = fence_from_config(cfg)
    assert plan.info["route_problems"] == []
    # D50's chain check only where the chain flies (T11-10: column relays are checked by their search)
    assert plan.info["relay_chain_problems"] == [] or plan.info["chain_problems_not_flown"]
    # the line's turn points, every lane, and the relays' places are inside with the plan margin
    for x in plan.lane_x.values():
        for y in (plan.y_turn, -plan.y_turn, 0.0):
            assert fence.inside(x, y), (x, y)
    for n in plan.roles:
        pts = out_route(plan, n, plan.pad_for(n, 1), working_point(plan, n, 0.0))
        assert fence.route_inside([plan.pad_for(n, 1)] + [p[:2] for p in pts])
    if man == MANIFEST_1KM:
        assert plan.info["surveyors"] == 12 and plan.info["spacing_m"] == pytest.approx(82.9, abs=0.1)
        assert cfg["conductor"]["relays"] == "columns" and len(cfg["conductor"]["columns_x"]) == 6
        assert sorted(set(cfg["conductor"]["columns_z"])) == [30.0, 54.0]


def test_rectangle_fence_and_the_corridor_behind_the_switch():
    from mission.safety import fence_from_config
    rect = fence_from_config(cfg_for(MANIFEST_1KM, area="rectangle"))
    corr = fence_from_config(cfg_for(MANIFEST_1KM, mode="two_sortie", area="corridor"))
    assert rect.inside(-620.0, 0.0, 5.0) and rect.inside(-560.0, 300.0) and not rect.inside(-560.0, 497.0)
    assert not corr.inside(-560.0, 300.0) and corr.inside(-560.0, 0.0, 5.0)
    # the conductor's vectorised test (the V's numbers, T11-7) is the rectangle
    from mission.conductor.geometry import Geometry
    cfg = cfg_for(MANIFEST_1KM)
    v = cfg["geofence"]["v"]
    assert v["gcs_half_width_m"] == v["edge_half_width_m"] == 500.0


def test_layers_checked_against_r_safe():
    from mission.world import apply_layers, check_layers
    cfg = load_config(manifest=MANIFEST_1KM)
    assert (cfg["survey_alt_m"], cfg["transit_out_alt_m"], cfg["transit_back_alt_m"]) == (30.0, 54.0, 78.0)
    assert check_layers(cfg, PARAMS) == []
    for work, tr, ok in ((45, [20, 70], True), (60, [12, 36], True), (60, [20, 40], False), (35, [11, 59], False),
                         (30, [54, 82], False)):
        c = copy.deepcopy(cfg)
        c["layers"].update(work_m=work, transit_m=tr)
        assert (check_layers(c, PARAMS) == []) is ok, (work, tr)
        apply_layers(c)
        assert c["transit_out_alt_m"] == min(tr) and c["transit_back_alt_m"] == max(tr)   # OUT = the lower
    # R_SAFE from params.yaml: 25 m needs 29 m between layers
    assert check_layers(cfg, dict(PARAMS, R_SAFE=25.0))


def _check_layout(g, r, hop):
    """Every rule of the column layout r checked directly (3D) at every line position."""
    xs, fs, zs = np.array(r["xs"]), np.array(r["fs"]), np.array(r["zs"])
    n = len(xs)
    for Y in g["ys"]:
        P = np.stack([xs, fs * Y, zs], axis=1)
        S = np.array([g["lane_x"], Y, g["alt"]])
        chain = [np.array(g["gcs"])] + list(P) + [S]
        assert max(np.linalg.norm(b - a) for a, b in zip(chain[:-1], chain[1:])) <= hop + 1e-6
        for i in range(n):
            assert np.linalg.norm(P[i] - S) >= 24.0 - 1e-6
            for j in range(i + 1, n):
                assert np.linalg.norm(P[i] - P[j]) >= 24.0 - 1e-6


def test_column_search_follows_r_comm_and_keeps_every_rule():
    from mission.conductor.columns import column_geo, resolve_or_chain, search_columns
    cfg = cfg_for(MANIFEST_1KM)
    man = kit_manifest(24, MANIFEST_1KM)
    # one height, the old rule (hops <= 0.95 R_COMM): 5 relays with no slack (T11 part B)
    old = copy.deepcopy(cfg)
    old["planner"]["spacing_margin"] = 0.95
    old["conductor"]["column_alt_layer"] = "off"
    g = column_geo(old, PARAMS, man)
    r = search_columns(g)
    assert r["n"] == 5 and r["slack"] >= 0.0 and set(r["zs"]) == {30.0}
    _check_layout(g, r, 95.0)
    assert search_columns(column_geo(old, dict(PARAMS, R_COMM=150.0), man))["n"] == 3
    with pytest.raises(ValueError):
        search_columns(column_geo(old, dict(PARAMS, R_COMM=75.0), man), n_max=8)
    c75 = copy.deepcopy(old)
    resolve_or_chain(c75, dict(PARAMS, R_COMM=75.0), man)
    assert c75["conductor"]["relays"] == "chain" and "error" in c75["conductor"]["columns_found"]
    # T11 Review 1 items 1-2 (the default): hops <= 0.85 R_COMM, and with any one relay lost the
    # survivors have their own layout at 0.95 R_COMM; every second relay 24 m above (54 m)
    g = column_geo(cfg, PARAMS, man)
    assert g["hop"] == pytest.approx(85.0) and g["hop_loss"] == pytest.approx(95.0) and g["z_alt"] == 54.0
    r = search_columns(g)
    assert r["n"] == 6 and r["slack"] > 3.0 and sorted(set(r["zs"])) == [30.0, 54.0]
    _check_layout(g, r, 85.0)
    lo = r["loss_layout"]
    _check_layout(g, dict(lo), 95.0)
    assert lo["n"] == r["n"] - 1
    # R_COMM 75 now has columns (two heights), R_COMM 50 still none -> the chain
    assert search_columns(column_geo(cfg, dict(PARAMS, R_COMM=75.0), man))["n"] == 9
    c50 = copy.deepcopy(cfg)
    resolve_or_chain(c50, dict(PARAMS, R_COMM=50.0), man)
    assert c50["conductor"]["relays"] == "chain"


def test_lane_spacing_keeps_the_85_m_rule_and_survives_one_loss():
    from mission.mission_plan import plan_lanes_85
    cfg = cfg_for(MANIFEST_1KM)
    for rc, h in ((100.0, 30.0), (100.0, 50.0), (75.0, 40.0), (150.0, 60.0)):
        c = copy.deepcopy(cfg)
        c["survey_alt_m"] = h
        L = plan_lanes_85(c, dict(PARAMS, R_COMM=rc), (-500.0, 500.0, -500.0, 500.0), h)
        n = len(L.xs)
        assert L.spacing <= 0.85 * rc + 1e-6
        assert (L.xs[-1] - L.xs[0]) / (n - 2) <= 0.95 * rc + 1e-6       # one surveyor lost, re-spaced


def test_report_names_its_image_and_relays_in_order(tmp_path):
    """LOGGING.md (23-24 Nov): the report record has marker_id, image and the relaying vehicles
    in relay order (stamped on the radio message by every node that passes it on)."""
    from mission.radio import GCS
    from mission.tests.test_radio import network, run
    pos = {"S1": (150, 0, 20), "S0": (90, 0, 20), "R0": (40, 0, 20)}
    medium, stacks, inbox, clock = network(pos, chain=["S1", "S0", "R0", GCS], gcs=(-20, 0, 2))
    for s in stacks.values():
        s.flood("HEARTBEAT", None, 80)
    run(medium, clock, 0.2)
    stacks["S1"].send("POI_REPORT", GCS, {"id": 4}, 15000)
    run(medium, clock, clock.t + 2.0)
    (msg, _t), = inbox[GCS][-1:]
    assert msg.route == ["S0", "R0"]
    # the team log record
    from analysis.team_log_check import check_file
    from mission.team_log import TeamLog
    os.makedirs(tmp_path / "images")
    (tmp_path / "images" / "report_4_crop.jpg").write_bytes(b"\xff\xd8jpeg")
    team = TeamLog(str(tmp_path))
    team.mission(0.0, "start")
    team.report(10.0, dict(id=4, x=1.0, y=2.0, drone="S1", detect_t=9.0, confirm_t=9.5,
                           confidence={"confirming_frames": 3}),
                images=["report_4_crop.jpg"], relays=msg.route)
    team.comms(10.0, "S1", "GCS", "POI_REPORT", {"id": 4})
    team.close()
    rec = [json.loads(l) for l in open(team.path) if '"report"' in l][0]
    assert rec["marker_id"] == 4 and rec["vehicles"] == ["S1", "S0", "R0"] and rec["image"] == "images/report_4_crop.jpg"
    assert (tmp_path / "team_log" / "images" / "report_4_crop.jpg").exists()
    counts, problems = check_file(team.path)
    assert problems == []
    # comms are required now: a log without them fails the check
    team2 = TeamLog(str(tmp_path / "b"))
    team2.mission(0.0, "start")
    team2.close()
    assert any("comms" in p for _i, p in check_file(team2.path)[1])


def test_two_sortie_plan_flies_column_relays_on_two_heights():
    """T11 Review 1 item 4a: mission.relays columns in the two-sortie mission. The relays' second
    layer is the OUT layer at 30 m, so out-going and recall traffic fly HOME (T11-12)."""
    from mission.conductor.columns import ColumnGeo
    from mission.mission_plan import plan_mission
    cfg = cfg_for(MANIFEST_1KM, mode="two_sortie")
    cfg["mission"]["refuse_bad_plan"] = False                 # the 1 km timeline does not fit (report)
    plan = plan_mission(cfg, PARAMS, kit_manifest(24, MANIFEST_1KM))
    geo = plan.relay_geo
    assert isinstance(geo, ColumnGeo) and plan.n_relays == 6
    assert plan.out_alt == plan.back_alt == 78.0 and cfg["mission"]["recall_alt_m"] == 78.0
    assert cfg["mission"]["gate_wait_alt_m"] == 54.0
    for y in np.linspace(-plan.y_turn, plan.y_turn, 41):
        end = (plan.x_near, y)
        pts = geo.points(end, 6)
        assert sorted({p[2] for p in pts}) == [30.0, 54.0]
        assert max(geo.hops(end, 6)) <= 85.0 + 1e-6               # the 85 m rule
        assert max(geo.hops(end, 5)) <= 95.0 + 1e-6               # one relay lost: the n - 1 layout
        for i in range(6):
            assert plan.fence.inside(pts[i][0], pts[i][1])
            for j in range(i + 1, 6):
                assert np.linalg.norm(np.subtract(pts[i], pts[j])) >= 24.0 - 1e-6
    assert plan.info["route_problems"] == []
