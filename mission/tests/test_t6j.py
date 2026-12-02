"""
Tests for task T6j (recall lab, D35): the lab profile's parts that are new code.
  * the GCS sends RECALL once every surveyor has been "lab_at_turn" for lab_hold_s;
  * a relay trusts the westmost surveyor's heartbeat while it is "lab_at_turn" (it did not,
    and the relays followed the sweep schedule instead: the first lab dry run lost the chain);
  * the lab stall only happens in the lab, only to the named drone, only once;
  * tools/lab/make_round.py turns next_round.yaml into lane runs with the right overrides.
"""

import importlib.util
import os
import types

import yaml

from mission.agents.base import Entry, NeighbourTable
from mission.agents.flight import MissionDrone, MissionRelay
from mission.agents.ground import MissionGcs
from mission.tests.t6_config import load_t6_config
from mission.settings import REPO_ROOT, load_config

CFG = load_t6_config()   # T7r2: the T6-era values (mission/tests/t6_config.py)
M = CFG["mission"]
LAB = dict(M, **CFG["recall_lab"])


def test_recall_lab_profile_values():
    assert CFG["recall_lab"]["lab_mode"] is True
    assert CFG["recall_lab"]["lab_turn"] in ("north", "south")
    assert CFG["recall_lab"]["lab_radio_schedule"] == [] and CFG["recall_lab"]["lab_stall"] is None
    assert not M.get("lab_mode")                     # the real mission never runs in lab mode


def gcs(states, **mcfg):
    roles = {n: ("surveyor", i) for i, n in enumerate(states)}
    g = types.SimpleNamespace(mcfg=dict(LAB, **mcfg), drones=list(states), first_takeoff=0.0,
                              plan=types.SimpleNamespace(roles=roles, sweep_end_after_first_takeoff_s=1e9),
                              phase="sweep", events=[])
    g.st = lambda n: states[n]
    g.recalled = []
    g.begin_recall = lambda now, why: g.recalled.append((now, why))
    g.phase_lab = types.MethodType(MissionGcs.phase_lab, g)
    return g


def test_gcs_recalls_once_every_surveyor_has_been_at_the_turn_for_hold_s():
    states = {"A": "lab_at_turn", "B": "sweeping"}
    g = gcs(states)
    MissionGcs.phase_sweep(g, 10.0)
    assert g.recalled == []
    states["B"] = "lab_at_turn"
    MissionGcs.phase_sweep(g, 20.0)                  # all there: the hold starts
    MissionGcs.phase_sweep(g, 24.9)
    assert g.recalled == []
    MissionGcs.phase_sweep(g, 25.0)                  # lab_hold_s = 5
    assert g.recalled == [(25.0, "lab_at_turn")]


def test_relay_trusts_the_westmost_surveyor_while_it_is_at_the_turn():
    r = types.SimpleNamespace(table=NeighbourTable(1.0), t0=0.0,
                              plan=types.SimpleNamespace(westmost="W", x_near=-200.0))
    r.table._rows["W"] = Entry(-221.0, -229.0, 20.0, 0, 0, 0, 10.0, 10.0, "surveyor", 0, "lab_at_turn", 1, {})
    x, y, vx, vy, src = MissionRelay.near_estimate(r, 10.2)
    assert src == "heartbeat" and (x, y) == (-221.0, -229.0)


def stall_stub(name, mcfg):
    calls = []
    s = types.SimpleNamespace(name=name, mcfg=mcfg, clock=lambda: 0.0, stop_event=types.SimpleNamespace(is_set=lambda: True))
    s.vertical = lambda z, v, tol=0.5, accel=None: calls.append(("vertical", z))
    s.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(x=0.0, y=0.0, z=25.0),
                                    motion=types.SimpleNamespace(rate_hz=5))
    s.log = types.SimpleNamespace(event=lambda *a, **k: calls.append(("event", a[1])))
    return s, calls


def test_lab_stall_only_in_the_lab_only_the_named_drone_only_once():
    st = {"drone": "D", "seconds": 8, "at_m": 5}
    s, calls = stall_stub("D", dict(M, lab_stall=st))          # not in lab mode: nothing
    MissionDrone.lab_stall(s, 20.0)
    assert calls == []
    s, calls = stall_stub("E", dict(LAB, lab_stall=st))        # another drone: nothing
    MissionDrone.lab_stall(s, 20.0)
    assert calls == []
    s, calls = stall_stub("D", dict(LAB, lab_stall=st))
    MissionDrone.lab_stall(s, 20.0)
    assert calls == [("vertical", 25.0), ("event", "lab_stall")]
    MissionDrone.lab_stall(s, 20.0)                            # its second climb: no stall
    assert len(calls) == 2


def load_make_round():
    p = os.path.join(REPO_ROOT, "tools", "lab", "make_round.py")
    spec = importlib.util.spec_from_file_location("make_round", p)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_make_round_disturbance_overrides():
    mr = load_make_round()
    assert mr.disturbance_overrides(None) == {}
    assert mr.disturbance_overrides({"ber": 1e-4}) == {"recall_lab.lab_radio_schedule": [[0.0, "ber", 1e-4]]}
    assert mr.disturbance_overrides({"loss": 0.1}) == {"recall_lab.lab_radio_schedule": [[0.0, "extra_loss", 0.1]]}
    assert mr.disturbance_overrides({"stall": {"drone": "X", "seconds": 7}}) == \
        {"recall_lab.lab_stall": {"drone": "X", "seconds": 7.0, "at_m": 5.0}}
    # every override key the lab uses exists in mission.yaml (mission.run --set refuses typos)
    for key in ("recall_lab.lab_turn", "recall_lab.lab_radio_schedule", "recall_lab.lab_stall", "mission.run_tag"):
        sec, k = key.split(".")
        assert k in CFG[sec]


def test_lab_settings_file():
    lab = yaml.safe_load(open(os.path.join(REPO_ROOT, "tools", "lab", "lab.yaml")))
    assert lab["max_rounds"] == 10 and lab["lanes"] >= 1 and lab["max_min"] > lab["expected_min"]


# ----- T6j round 2 (D35): the release follows real progress; trip home at 7 m/s -----------
from mission.mission_plan import route_after, route_distance           # noqa: E402


def test_route_geometry_helpers():
    pts = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)]
    assert route_distance(pts, (50.0, 30.0)) == 30.0
    assert route_distance(pts, (130.0, 50.0)) == 30.0
    assert route_distance([(5.0, 0.0)], (5.0, 40.0)) == 40.0
    assert route_after(pts, 150.0) == [(100.0, 50.0), (100.0, 100.0)]
    assert route_after(pts, 0.0) == [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)]


def route_gcs(**mcfg):
    """A GCS for the trickle phase with a real-looking plan: a line of surveyors at y = -229
    (S2 east, S1 west), the relay R1 on the chain, pads near the GCS at x = -356."""
    spine = ["R1", "S1", "S2"]
    pads = {"R1": (-356.0, 0.0), "S1": (-356.0, 6.0), "S2": (-350.0, 6.0)}
    plan = types.SimpleNamespace(spine_order=spine, pads=pads, x_near=-200.0,
                                 roles={"R1": ("relay", 0), "S1": ("surveyor", 0), "S2": ("surveyor", 1)})
    g = types.SimpleNamespace(mcfg=dict(M, **mcfg), table=NeighbourTable(1.0), name="GCS",
                              params={"R_SAFE": 20.0}, plan=plan, phase="recall", events=[], grants=[])
    g.log = types.SimpleNamespace(event=lambda t, kind, **k: g.events.append((t, kind, k)))
    g.grant = lambda what, names, now: g.grants.append((now, what, tuple(names)))
    g.st = lambda n: g.table.get(n).state if g.table.get(n) else None
    for f in ("trickle_mode", "begin_trickle", "trickle_block", "route_block", "phase_land_trickle",
              "phase_land"):
        setattr(g, f, types.MethodType(getattr(MissionGcs, f), g))
    return g


def hear_at(g, n, state, x, y, z=20.0):
    g.table._rows[n] = Entry(x, y, z, 0, 0, 0, 0.0, 0.0, "", None, state, 1, {})


def test_round2_values_come_from_config():
    assert M["recall_route_clear_rsafe"] == 2.0 and M["recall_speed_mps"] == 7.0
    assert M["recall_speed_mps"] < CFG["speed_mps"]


def test_round2_a_stalled_drone_holds_the_next_go_home_back_until_it_has_passed():
    """Round 1 lane 10 / 12: the previous drone stalls on its climb where it waited; after
    the 25 s gap it is still 55 m east of the next one (more than 40 m sideways, so D34 a lets
    it go), but its route home runs right over the next one's column."""
    g = route_gcs()
    hear_at(g, "S2", "waiting_home", -145.0, -229.0)
    hear_at(g, "S1", "waiting_home", -200.0, -229.0)
    hear_at(g, "R1", "waiting_home", -280.0, -120.0)
    g.begin_trickle(["R1", "S1", "S2"], 0.0)
    g.phase_land(0.0)                                           # S2 goes first
    hear_at(g, "S2", "climbing", -145.0, -229.0, z=25.0)
    g.phase_land(1.0)                                           # S2 left at 1.0
    g.phase_land(60.0)                                          # stalled at 25 m for a minute
    assert all(gr[2] != ("S1",) for gr in g.grants)
    assert g._trickle_wait == "route:S2"
    hear_at(g, "S2", "to_pad", -230.0, -199.0, z=45.0)          # past S1, turned toward the pad
    g.phase_land(61.0)                                          # its route is now > 40 m from S1
    assert route_distance([(-230.0, -199.0), (-350.0, 6.0)], (-200.0, -229.0)) > 40.0
    assert g.grants[-1] == (61.0, "home", ("S1",))


def test_round2_every_earlier_drone_counts_not_only_the_previous_one():
    g = route_gcs()
    hear_at(g, "S2", "waiting_home", -145.0, -229.0)
    hear_at(g, "S1", "waiting_home", -200.0, -229.0)
    hear_at(g, "R1", "waiting_home", -280.0, -120.0)
    g.begin_trickle(["R1", "S1", "S2"], 0.0)
    g.phase_land(0.0)
    hear_at(g, "S2", "climbing", -145.0, -229.0, z=30.0)
    g.phase_land(1.0)
    hear_at(g, "S2", "to_pad", -260.0, -150.0, z=45.0)          # S2 late, still heading for R1
    g.phase_land(30.0)
    assert g.grants[-1] == (30.0, "home", ("S1",))              # S1's column is clear
    hear_at(g, "S1", "to_pad", -330.0, -50.0, z=45.0)           # S1 almost home, far from R1
    g.phase_land(31.0)                                          # (S1 left at 31.0)
    g.phase_land(70.0)                                          # gap over, S1 clear of R1 ...
    assert route_distance([(-260.0, -150.0), (-350.0, 6.0)], (-280.0, -120.0)) < 40.0
    assert g._trickle_wait == "route:S2"                        # ... but S2 still passes over R1
    hear_at(g, "S2", "landed", -350.0, 6.0, z=0.2)
    g.phase_land(71.0)
    assert g.grants[-1] == (71.0, "home", ("R1",))


def test_round2_quiet_earlier_drone_blocks_and_rule_can_be_switched_off():
    g = route_gcs()
    hear_at(g, "S2", "waiting_home", -145.0, -229.0)
    hear_at(g, "S1", "waiting_home", -200.0, -229.0)
    g.begin_trickle(["S1", "S2"], 0.0)
    g._trickle = ["S2", "S1"]
    g.phase_land(0.0)
    hear_at(g, "S2", "to_pad", -145.0, -229.0, z=45.0)
    g.phase_land(1.0)
    del g.table._rows["S2"]                                     # not heard any more
    assert g.route_block("S1", 1) == "unknown:S2"               # unknown = not clear (safe side)
    g2 = route_gcs(recall_route_clear_rsafe=0)
    g2._trickle = ["S2", "S1"]
    assert g2.route_block("S1", 1) is None


def test_round2_trip_home_flies_at_recall_speed():
    from mission.tests.test_t6h import TripStub
    s = TripStub()
    seen = {}
    s.fly_path = lambda pts, z, tol=None, speed=None, accel=None, start_accel=None: seen.update(
        speed=speed, start_accel=start_accel)
    MissionDrone.trickle_home(s)
    assert seen == {"speed": 7.0, "start_accel": M["start_accel_mps2"]}


def test_round2_planner_models_the_route_rule_and_keeps_the_cap():
    """The planner's trickle model uses the same two rules: every sortie stays within the
    cap, and the slower trip home and the route rule cost sweep time, never gain it."""
    from mission.tests.test_t6h import planner
    on = planner()()
    off = planner()(recall_route_clear_rsafe=0, recall_speed_mps=None)
    e = on.info["expected"]
    assert max(e["sortie_s"].values()) <= on.info["sortie_cap_s"] + 1e-6
    assert on.info["sweep_end_after_first_takeoff_s"] <= off.info["sweep_end_after_first_takeoff_s"] + 1e-6
    land_on, land_off = e["landing"], off.info["expected"]["landing"]
    assert max(land_on.values()) - min(land_on.values()) >= max(land_off.values()) - min(land_off.values()) - 1e-6


# ----- lab_check: holds the mission ends without a "safety_hold_end" ----------------------
def run_lab_check(tmp_path, events):
    import json
    from analysis import lab_check
    d = tmp_path / "run"
    d.mkdir()
    (d / "summary.json").write_text(json.dumps({"landed": {}, "end": "done"}))
    (d / "events.jsonl").write_text("\n".join(json.dumps(e) for e in events) + "\n")
    (d / "connectivity.csv").write_text("t_common_s,drone,path_to_gcs\n")
    lab_check.main(str(d))
    return json.loads((d / "lab_check.json").read_text())["freezes"]


def ev(t, kind, node, **k):
    return dict(t_common_s=t, kind=kind, node=node, **k)


def test_lab_check_take_off_wait_ends_at_take_off(tmp_path):
    f = run_lab_check(tmp_path, [ev(66.5, "safety_hold", "A", state="before_takeoff"),
                                 ev(67.0, "takeoff", "A"), ev(860.0, "landed", "A")])
    assert f == []


def test_lab_check_long_take_off_wait_is_still_a_freeze(tmp_path):
    f = run_lab_check(tmp_path, [ev(10.0, "safety_hold", "A", state="before_takeoff"),
                                 ev(80.0, "takeoff", "A"), ev(860.0, "landed", "A")])
    assert len(f) == 1 and f[0].startswith("A held 70.0 s")


def test_lab_check_give_way_ends_a_hold_but_an_open_hold_is_a_freeze(tmp_path):
    f = run_lab_check(tmp_path, [ev(757.6, "safety_hold", "A", state="climbing"),
                                 ev(760.9, "give_way", "A"), ev(860.0, "landed", "A")])
    assert f == []
    second = tmp_path / "second"
    second.mkdir()
    f = run_lab_check(second, [ev(700.0, "safety_hold", "A", state="to_pad"), ev(860.0, "landed", "B")])
    assert f == ["A still holding after 160 s"]
