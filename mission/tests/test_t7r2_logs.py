"""
T7r2 log tests: LOGGING.md records (mission/team_log.py) and their checker; the governor's
10 m/s 3D command limit; the kill-switch helpers.
"""

import json
import types

import pytest

from analysis.team_log_check import check_file, check_record
from mission.team_log import TeamLog, feed_text
from mission.run import kill_target, kill_time
from mission.sweep import LineSchedule


def test_team_log_records_validate(tmp_path):
    t = TeamLog(str(tmp_path))
    t.mission(1.0, "start", note="x")
    t.report(5.0, {"id": 3, "x": 1.0, "y": 2.0, "drone": "d1", "detect_t": 4.0, "confidence": {"confirming_frames": 4},
                   "pose": {"enu": [1, 2, 20]}, "crop": b"123"}, images=["a.jpg"])
    t.detection(4.5, "d1", 3, 1.0, 2.0, 4, (1, 2, 20))
    t.state(2.0, "d1", "sweeping", task="sortie 1")
    t.command(2.0, "d1", "SET_POSITION_TARGET_LOCAL_NED", {"enu": [1, 2, 3]}, setpoint=True)
    t.command(2.5, "d1", "SET_POSITION_TARGET_LOCAL_NED", {"enu": [1, 2, 3]}, setpoint=True)   # thinned
    t.comms(3.0, "GCS", ["d1"], "COMMAND", {"cmd": "GRANT", "what": "home", "to": ["d1"], "sortie": 1})
    t.mission(9.0, "end", note="done")
    t.close()
    counts, problems = check_file(t.path)
    assert problems == []
    assert counts == {"mission": 2, "report": 1, "detection": 1, "state": 1, "command": 1, "comms": 1}
    recs = [json.loads(l) for l in open(t.path)]
    assert recs[1]["position"] == {"enu": [1.0, 2.0, 0.0]} and "crop" not in json.dumps(recs)
    assert recs[3]["state"] == "SEARCH"
    assert any("GO HOME" in f["text"] for f in t.feed)


def test_checker_finds_bad_records():
    assert check_record({"kind": "mission", "sim_time": 1, "event": "begin", "note": ""})
    assert check_record({"kind": "report", "sim_time": 1, "marker_id": 2, "position": {"enu": [1, 2]},
                         "confidence": 1, "vehicles": ["a"]})
    assert check_record({"kind": "state", "vehicle": "a", "state": "X", "task": ""})          # no sim_time
    assert check_record({"kind": "nonsense", "sim_time": 1})


def test_feed_text_lost_and_reports():
    assert "LOST" in feed_text({"kind": "comms", "type": "COMMAND", "from": "GCS", "to": "*",
                                "summary": {"cmd": "LOST", "name": "r1"}})
    assert feed_text({"kind": "command", "sim_time": 1}) is None


def test_governor_never_commands_more_than_10_in_3d():
    from mission.fleet import SpeedGovernor
    from mission.tests.test_t6c import Clock, SimDrone
    clock = Clock()
    d = SimDrone(clock)
    g = SpeedGovernor(d, clock, 10.0, 2.5, 3.0, 2.5, 1.0, 1.0, limit_3d_mps=10.0)
    for _ in range(200):
        clock.t += 0.2
        g.send(1000.0, 0.0, 200.0, velocity=(10.0, 0.0, 3.0))
    assert g.stats["max_cmd_3d_mps"] <= 10.0 + 1e-9
    assert g.stats["max_cmd_h_mps"] <= 10.0 + 1e-9


def test_kill_time_middle_and_turn():
    sched = LineSchedule(-221.0, 229.0, 10, 9.5, 2.5, 1.0)
    gcs = types.SimpleNamespace(t0s={1: 1000.0}, k=1, sched=sched)
    t_turn = kill_time({"at": "turn", "pass": 3, "sortie": 1}, gcs)
    t_mid = kill_time({"at": "middle", "pass": 3, "sortie": 1}, gcs)
    assert t_turn == 1000.0 + sched.starts[3]
    assert abs(sched.ref(t_mid - 1000.0)[1]) < 1.0               # the line at y = 0
    assert abs(abs(sched.ref(t_turn - 1000.0)[1]) - 229.0) < 0.5  # at a turn row
    assert kill_time({"at": 60, "sortie": 2}, gcs) is None        # sortie 2 not started
    plan = types.SimpleNamespace(name_of=lambda r, i: f"{r}{i}")
    assert kill_target({"target": "relay:1"}, plan) == "relay1"


def test_turn_pull_in_changes_the_schedule_from_one_segment():
    a = LineSchedule(-221.0, 229.0, 10, 9.5, 2.5, 1.0)
    b = LineSchedule(-221.0, 229.0, 10, 9.5, 2.5, 1.0)
    b.set_turn_y(4, 175.0)
    assert a.starts[:5] == b.starts[:5]
    seg = b.segments[4]
    assert abs(seg.start[1]) == 229.0 and abs(seg.end[1]) == 175.0 and seg.start[1] * seg.end[1] < 0
    assert all(abs(s.end[1]) == 175.0 for s in b.segments[4:])


def test_panel_kill_switch_endpoint(tmp_path):
    from mission.panel.server import Panel
    from mission.settings import load_config
    pcfg = load_config()["panel"]
    calls = []

    def kill(name):
        calls.append(name)
        return (name == "d1"), ("d1: radio off, crash" if name == "d1" else "unknown drone")
    events = []
    log = types.SimpleNamespace(event=lambda t, kind, **f: events.append((kind, f)))
    p = Panel(pcfg, lambda: {}, lambda n, v: None, lambda: (True, ""), lambda: (True, ""), str(tmp_path),
              lambda: 12.0, log, kill=kill)
    assert p.kill({"drone": "d1"})[0] == 200 and calls == ["d1"]
    assert p.kill({"drone": "zz"})[0] == 409
    assert p.kill({"nope": 1})[0] == 400
    assert ("panel_kill", {"source": "panel", "drone": "d1", "accepted": True, "message": "d1: radio off, crash"}) in events
    assert Panel(pcfg, lambda: {}, None, None, None, str(tmp_path), lambda: 0).kill({"drone": "d1"})[0] == 409


def test_governor_pulls_a_point_outside_the_fence_back_inside():
    from mission.fleet import SpeedGovernor
    from mission.safety import fence_from_config
    from mission.settings import load_config
    from mission.tests.test_t6c import Clock, SimDrone
    fence = fence_from_config(load_config())
    clock = Clock()
    d = SimDrone(clock)
    sent = []
    d.send_target = lambda x, y, z, h, velocity=None, acceleration=None: sent.append((x, y, z)) or True
    g = SpeedGovernor(d, clock, 10.0, 2.5, 3.0, 2.5, 1.0, 1.0, limit_3d_mps=10.0, fence=fence)
    g.g, g.u, g.last_t = [-300.0, 20.9, 45.0], [0.0, 3.0, 0.0], 0.0
    clock.t = 0.2
    g.send(-300.0, 30.0, 45.0, velocity=(0.0, 3.0, 0.0))        # a target 9 m outside the corridor
    assert sent and fence.contains(*sent[-1]) and g.stats["fence_clamped"] >= 1


def test_fake_clock_absorbs_a_machine_pause(monkeypatch):
    from mission.tools import t5_dry_run
    wall = [1000.0]
    monkeypatch.setattr(t5_dry_run.time, "time", lambda: wall[0])
    c = t5_dry_run.FakeClock(2.0, max_step_wall_s=0.25)
    t0 = c()
    wall[0] += 0.1
    assert c() == pytest.approx(t0 + 0.2)          # normal: 2x wall time
    wall[0] += 2.0                                  # the machine paused for 2 s
    assert c() == pytest.approx(t0 + 0.2 + 0.5)    # only 0.25 wall s counted
    assert c.stalls == 1 and c.stalled_wall_s == pytest.approx(1.75)


def test_governor_fence_guard_stops_a_drift_toward_the_corridor_wall():
    from mission.fleet import SpeedGovernor
    from mission.safety import fence_from_config
    from mission.settings import load_config
    from mission.tests.test_t6c import Clock, SimDrone
    fence = fence_from_config(load_config())
    clock = Clock()
    d = SimDrone(clock)
    sent = []
    d.send_target = lambda x, y, z, h, velocity=None, acceleration=None: sent.append((x, y, velocity)) or True
    g = SpeedGovernor(d, clock, 10.0, 2.5, 3.0, 2.5, 1.0, 1.0, limit_3d_mps=10.0, fence=fence)
    g.g, g.u, g.last_t = [-300.0, 15.0, 20.0], [-3.0, 4.0, 0.0], 0.0
    clock.t = 0.2
    g.send(-310.0, 40.0, 20.0, velocity=(-3.0, 6.0, 0.0))        # asked toward the corridor wall
    vx, vy, _vz = sent[-1][2]
    assert vy <= 1e-6 and vx < 0                                   # sideways part removed, along kept
    assert g.stats["fence_guard"] >= 1


def test_leash_does_not_undo_braking():
    from mission.fleet import SpeedGovernor
    from mission.safety import fence_from_config
    from mission.settings import load_config
    from mission.tests.test_t6c import Clock, SimDrone
    cfg = load_config()
    clock = Clock()
    d = SimDrone(clock)
    d.telemetry = lambda: types.SimpleNamespace(x=0.0, y=-200.0, z=20.0, vx=0.0, vy=-9.7, vz=0.0, speed=9.7)
    d.send_target = lambda *a, **k: True
    g = SpeedGovernor(d, clock, 10.0, 2.5, 3.0, 2.5, 1.0, 1.0, leash_m=1.5, leash_mps=1.5, lag_s=0.09,
                      no_ratchet=False, limit_3d_mps=10.0, fence=fence_from_config(cfg))
    g.g, g.u, g.last_t = [0.0, -196.0, 20.0], [0.0, -6.0, 0.0], 0.0      # braking: command slower
    clock.t = 0.2
    g.brake()
    assert g.stats["leash"] == 0 and g.stats["leash_skipped_braking"] == 1
    assert abs(g.u[1]) < 6.0


def test_fence_guard_also_judges_the_real_drones_motion():
    from mission.fleet import SpeedGovernor
    from mission.safety import fence_from_config
    from mission.settings import load_config
    from mission.tests.test_t6c import Clock, SimDrone
    cfg = load_config()
    clock = Clock()
    d = SimDrone(clock)
    # the drone flies 3.6 m/s toward the corridor-exit corner (-250, 21); the command is slow
    d.telemetry = lambda: types.SimpleNamespace(x=-247.9, y=25.2, z=20.0, vx=-3.6, vy=-2.8, vz=0.0, speed=4.6)
    g = SpeedGovernor(d, clock, 10.0, 2.5, 3.0, 2.5, 1.0, 1.0, leash_m=1.5, leash_mps=1.5, lag_s=0.09,
                      no_ratchet=False, limit_3d_mps=10.0, fence=fence_from_config(cfg))
    g.g = [-246.2, 25.3, 20.0]
    u = g._fence_velocity([-1.0, -2.0, 0.0])
    assert u[0] > -1.0 + 1e-6 or u[1] > -2.0 + 1e-6                # the part toward the fence is cut
    assert g.stats["fence_guard"] == 1


def test_governor_from_config_keeps_every_commanded_point_clamp_m_inside():
    """Decision 92 (lab run, real simulator): a command swung to 0.5 m from the corridor side
    and the drone touched it. Every commanded point now stays geofence.clamp_m inside."""
    from mission.fleet import SpeedGovernor
    from mission.settings import load_config
    from mission.tests.test_t6c import Clock, SimDrone
    cfg = load_config()
    clock = Clock()
    d = SimDrone(clock)
    sent = []
    d.send_target = lambda x, y, z, h, velocity=None, acceleration=None: sent.append((x, y, z)) or True
    g = SpeedGovernor.from_config(d, clock, cfg)
    assert g.fence_clamp_m == cfg["geofence"]["clamp_m"] and g.fence_guard_m == cfg["geofence"]["guard_m"]
    g.g, g.u, g.last_t = [-265.0, -19.6, 45.0], [-4.0, 0.0, 0.0], 0.0
    clock.t = 0.2
    g.send(-266.0, -20.0, 45.0, velocity=(-4.0, 0.0, 0.0))         # 1 m inside the corridor side
    assert sent and g.fence.depth(sent[-1][0], sent[-1][1]) >= cfg["geofence"]["clamp_m"] - 1e-6
    sent.clear()
    g.send(-267.0, -10.0, 45.0, velocity=(-4.0, 0.0, 0.0))         # well inside: untouched
    assert sent and abs(sent[-1][1] - g.g[1]) < 1e-9 and g.fence.depth(sent[-1][0], sent[-1][1]) > 5


def test_relay_fence_guard_judges_the_real_drone_more_cautiously():
    """Decision 93 (lab run, real simulator, relay killed mid-line): a re-spacing relay at
    (-260, -2.5) flew north across the corridor at 6.65 m/s (then 8.6: autopilot overshoot)
    and touched the north side (y = 21). The old guard (brake 2.5 m/s^2, 1 s) saw nothing
    yet; with the relays' values from the config it removes the velocity toward the side."""
    from mission.fleet import SpeedGovernor
    from mission.settings import load_config
    from mission.tests.test_t6c import Clock, SimDrone
    cfg = load_config()
    clock = Clock()
    d = SimDrone(clock)
    d.telemetry = lambda: types.SimpleNamespace(x=-260.0, y=-2.5, z=20.0, vx=0.47, vy=6.65, vz=0.0, speed=6.67)
    g = SpeedGovernor.from_config(d, clock, cfg)
    g.g = [-260.0, -3.9, 20.0]
    want = [0.25, 6.5, 0.0]
    assert g._fence_velocity(list(want)) == want                    # surveyor values: no cut yet
    gf = cfg["geofence"]
    g.fence_real_decel_mps2, g.fence_react_s = gf["relay_real_decel_mps2"], gf["relay_react_s"]
    u = g._fence_velocity(list(want))
    assert u[1] < 1e-6                                               # the part toward y = +21 removed


def test_camera_drones_skip_the_spare():
    """Camera mission A (22 Nov) stopped at its start: the spare has no plan role (KeyError)."""
    from mission.run import camera_drones
    plan = types.SimpleNamespace(roles={"s0": ("surveyor", 0), "r0": ("relay", 0)})
    assert camera_drones(["s0", "r0", "spare"], plan) == ["s0"]
