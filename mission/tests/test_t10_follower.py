"""T10 part B (Dev 2): the TRACK message, the follower and the CPA brake."""
import os

import numpy as np
import pytest

from mission.agents.follower import CpaBrake, Follower
from mission.messages import TRACK_BYTES, decode_track, encode_track

GCS = (-365.0, 0.0, 2.0)


def line_track(seq, t_start, p0, v, n=13, dt=0.5, **kw):
    """A TRACK along a straight line from p0 at velocity v (the conductor's committed track)."""
    pts = np.array([np.asarray(p0, float) + np.asarray(v, float) * (k * dt) for k in range(n)])
    return dict(seq=seq, t_start=t_start, dt=dt, points=pts, arm=False, land_k=None, **kw)


def test_track_is_94_bytes_and_round_trips():
    rng = np.random.default_rng(1)
    m = dict(seq=123456, t_start=1834.5, dt=0.5, points=rng.uniform(-400, 400, (13, 3)), arm=True, land_k=7)
    b = encode_track(m, 17, GCS)
    assert len(b) == TRACK_BYTES == 94
    d = decode_track(b, GCS)
    assert np.abs(d["points"] - m["points"]).max() <= 0.05 + 1e-9     # int16 decimetres
    assert (d["seq"], d["drone_id"], d["dt"], d["land_k"], d["arm"]) == (123456, 17, 0.5, 7, True)
    assert d["t_start"] == pytest.approx(1834.5)


def test_track_refuses_what_it_cannot_carry():
    m = line_track(1, 0.0, (0, 0, 20), (1, 0, 0))
    with pytest.raises(ValueError):
        encode_track(dict(m, points=m["points"][:12]), 1, GCS)
    with pytest.raises(ValueError):
        encode_track(dict(m, points=m["points"] + 4000.0), 1, GCS)


def test_interpolation_position_velocity_acceleration():
    f = Follower("d", on_ground=False)
    # a parabola: x = t^2 (acceleration 2 m/s2), sampled every 0.5 s from t = 100
    pts = np.array([[(k * 0.5) ** 2, 5.0, 20.0] for k in range(13)])
    f.on_track(dict(seq=1, t_start=100.0, dt=0.5, points=pts, arm=False, land_k=None))
    pos, vel, acc, mode = f.step(101.25)
    assert mode == "fly"
    assert pos[0] == pytest.approx(0.5 * (1.0 + 2.25))          # linear between the 1.0 and 1.5 s points
    assert vel[0] == pytest.approx((2.25 - 1.0) / 0.5)
    assert acc[0] == pytest.approx(2.0)
    assert pos[1] == pytest.approx(5.0) and pos[2] == pytest.approx(20.0)


def test_newest_track_wins_and_old_ones_are_ignored():
    f = Follower("d", on_ground=False)
    f.on_track(line_track(5, 10.0, (0, 0, 20), (2, 0, 0)))
    assert not f.on_track(line_track(4, 9.0, (100, 0, 20), (2, 0, 0)))     # older: ignored
    assert not f.on_track(line_track(5, 10.0, (100, 0, 20), (2, 0, 0)))    # repeated: ignored
    pos, *_ = f.step(11.0)
    assert pos[0] == pytest.approx(2.0)
    assert f.ignored == 2


def test_five_lost_tracks_in_a_row_are_harmless():
    """The conductor sends a TRACK every second; each carries 6 s. With 5 in a row lost the drone
    still flies its committed track (the commit rule: what was sent never changes)."""
    v = np.array([9.0, 0.0, 0.0])
    ref = lambda t: np.array([0.0, 0.0, 20.0]) + v * t      # the committed track
    f = Follower("d", on_ground=False)
    lost = {3, 4, 5, 6, 7}
    for sec in range(0, 12):
        if sec not in lost:
            f.on_track(line_track(sec, float(sec), ref(sec), v))
        for k in range(10):
            t = sec + k / 10.0
            pos, vel, _acc, mode = f.step(t)
            assert mode == "fly", (t, mode)
            assert np.allclose(pos, ref(t)) and np.allclose(vel, v)


def test_track_runs_out_hold_last_point():
    f = Follower("d", on_ground=False)
    f.on_track(line_track(1, 0.0, (0, 0, 20), (3, 0, 0)))
    pos, vel, acc, mode = f.step(6.5)
    assert mode == "hold" and np.allclose(pos, (18.0, 0.0, 20.0)) and not vel.any() and not acc.any()


def test_land_flag_lands_at_that_point_and_no_lift_off_after():
    f = Follower("d", on_ground=False)
    pts = np.array([[0.0, 0.0, max(0.0, 5.0 - k)] for k in range(13)])
    f.on_track(dict(seq=1, t_start=0.0, dt=0.5, points=pts, arm=False, land_k=2))
    assert f.step(0.9)[3] == "fly"
    pos, _v, _a, mode = f.step(1.0)
    assert mode == "land" and pos[2] == pytest.approx(3.0)
    assert f.step(3.0)[3] == "land"                           # stays in LAND, whatever the track says
    f.landed()
    # T10-P-5: a drone whose LAND ended early still holds points above the pad: not a lift-off
    f.on_track(dict(seq=2, t_start=3.0, dt=0.5, points=pts + [0, 0, 2.0], arm=False, land_k=None))
    assert f.step(3.2)[3] == "idle"


def test_arm_then_lift_off_when_the_track_leaves_the_ground():
    f = Follower("d", on_ground=True)
    assert f.step(0.0)[3] == "idle"
    ground = np.zeros((13, 3))
    f.on_track(dict(seq=1, t_start=0.0, dt=0.5, points=ground, arm=True, land_k=None))
    assert f.step(1.0)[3] == "arm"
    climb = np.array([[0, 0, max(0.0, (k - 4) * 2.5)] for k in range(13)], float)   # leaves the pad at 2.0 s
    f.on_track(dict(seq=2, t_start=0.0, dt=0.5, points=climb, arm=True, land_k=None))
    assert f.step(2.0)[3] == "arm"
    pos, vel, _a, mode = f.step(2.5)
    assert mode == "fly" and pos[2] > 0.5 and vel[2] == pytest.approx(5.0)


def test_cpa_brake_fires_only_on_a_real_threat():
    b = CpaBrake(r_safe=20.0, horizon_s=3.0)
    me = (0.0, 0.0, 20.0)
    # head-on at 10 m/s closing, 40 m apart: 10 m apart after the 3 s horizon -> fires
    assert b.check(0.0, me, (5, 0, 0), [("x", 0.0, (40, 0, 20), (-5, 0, 0))]) is not None
    # parallel 24 m apart (the conductor's R_SAFE + 4 m): never fires
    assert b.check(0.0, me, (9, 0, 0), [("x", 0.0, (0, 24, 20), (9, 0, 0))]) is None
    # head-on but 100 m apart: the closest approach is beyond the 3 s horizon
    assert b.check(0.0, me, (5, 0, 0), [("x", 0.0, (100, 0, 20), (-5, 0, 0))]) is None
    # a drone on the ground and a stale heartbeat are ignored
    assert b.check(0.0, me, (0, 0, 0), [("g", 0.0, (5, 0, 0.0), (0, 0, 0))]) is None
    assert b.check(5.0, me, (0, 0, 0), [("s", 0.0, (5, 0, 20), (0, 0, 0))]) is None
    assert b.fired == 1


def _trap(dist, vmax, a):
    """A flyable move of `dist` m: speed up at a to vmax, cruise, slow down at a. (s(tau), duration)"""
    ta = vmax / a
    da = 0.5 * a * ta * ta
    if 2 * da > dist:
        ta = (dist / a) ** 0.5
        vmax, da = a * ta, 0.5 * dist
    tc = (dist - 2 * da) / vmax
    T = 2 * ta + tc

    def s(tau):
        tau = min(max(tau, 0.0), T)
        if tau < ta:
            return 0.5 * a * tau * tau
        if tau < ta + tc:
            return da + vmax * (tau - ta)
        u = T - tau
        return dist - 0.5 * a * u * u
    return s, T


def _flight(pad, t_lift):
    """A scripted committed track that a drone CAN fly (Review 2 item 1c: the follower no longer
    chases a track it cannot keep up with): on the pad, a climb to 20 m (up to 5 m/s, 2 m/s^2),
    30 m east (3 m/s, 1.5 m/s^2), down to 3 m (2 m/s), LAND from there."""
    up, T1 = _trap(20.0, 5.0, 2.0)
    east, T2 = _trap(30.0, 3.0, 1.5)
    down, T3 = _trap(17.0, 2.0, 2.0)

    def ref(t):
        x0, y0 = pad
        tau = t - t_lift
        if tau < 0:
            return np.array([x0, y0, 0.0])
        if tau < T1:
            return np.array([x0, y0, up(tau)])
        if tau < T1 + T2:
            return np.array([x0 + east(tau - T1), y0, 20.0])
        return np.array([x0 + 30.0, y0, 20.0 - down(tau - T1 - T2)])
    t_land = t_lift + T1 + T2 + T3                # at 3 m
    return ref, t_land


def test_conductor_drone_runs_no_t9_rule(monkeypatch):
    """T10 part B item 4: in conductor mode a drone flies only its TRACKs. Every run-time rule a
    T6 / T9 drone applied for itself (safety hold, yields, give-way, landing queue, the fly
    helpers with their holds) is made to raise; a drone still arms, lifts off, flies its track
    through the real radio (unicast TRACKs, 94 bytes), lands on the LAND flag and disarms."""
    import copy
    import threading
    import time as _t
    from mission.agents.follower import ConductorDrone
    from mission.mission_plan import plan_mission
    from mission.radio import GCS as GCS_NAME, Medium, NodeStack
    from mission.settings import load_config, load_params, runtime_params
    from mission.tools.t5_dry_run import FakeFleet
    from mission.tools.t6a_dry_run import kit_manifest

    called = []
    for rule in ConductorDrone.RULES:
        def boom(self, *a, _r=rule, **k):
            called.append(_r)
            raise AssertionError(f"T9 rule {_r} ran in conductor mode")
        monkeypatch.setattr(ConductorDrone, rule, boom)

    cfg = copy.deepcopy(load_config())
    cfg["fake_drone"] = dict(cfg["fake_drone"], takeoff_spinup_s=1.0)
    cfg["conductor"] = dict(cfg.get("conductor") or {}, takeoff_lead_s=1.0)
    params = load_params(cfg["params_file"])
    man = kit_manifest(24)
    plan = plan_mission(cfg, params, man, cfg["mission"]["extent_override"])
    fleet = FakeFleet(man, cfg, 10.0)
    name = [n for n in fleet.names if n not in plan.roles][0]       # a spare: it starts on its pad
    medium = Medium(fleet, {GCS_NAME: plan.gcs_xyz}, cfg["radio"], params["R_COMM"], fleet.sim_time, seed=1)
    stacks = {n: NodeStack(n, medium) for n in (GCS_NAME, name)}

    class Log:
        def __init__(self):
            self.events = []

        def event(self, t, kind, **kw):
            self.events.append((t, kind, kw))

    log = Log()
    agent = ConductorDrone(name, stacks[name], plan, cfg, log, fleet.drone(name), runtime_params(params, cfg))
    tel0 = fleet.drone(name).telemetry()
    pad = (tel0.x, tel0.y)
    t0 = fleet.sim_time()
    ref, t_land = _flight(pad, t0 + 6.0)
    agent.start()
    seq, next_send, worst = 0, t0, 0.0
    deadline = _t.time() + 30.0
    while _t.time() < deadline:
        now = fleet.sim_time()
        medium.advance(now)
        if now >= next_send and now < t_land + 2.0:
            seq += 1
            k0 = np.floor((now - t0) / 0.5) * 0.5 + t0
            pts = np.array([ref(k0 + 0.5 * k) for k in range(13)])
            ks = [k for k in range(13) if k0 + 0.5 * k >= t_land - 1e-9]
            msg = dict(seq=seq, t_start=k0, dt=0.5, points=pts, arm=True, land_k=ks[0] if ks else None)
            stacks[GCS_NAME].send_track(name, msg)
            next_send = now + 1.0
        tel = fleet.drone(name).telemetry()
        if t0 + 14.0 < now < t_land - 2.0:      # flying the track (after the climb has settled: it ends ~12.5 s)
            err = np.array([tel.x, tel.y, tel.z]) - ref(now)
            worst = max(worst, float(np.linalg.norm(err)))
            if os.environ.get("T10_DEBUG"):
                print(round(now - t0, 2), np.round(err, 2), agent.state, agent.follower.seq)
        if agent.state == "ground" and any(k == "t10_landed" for _t1, k, _kw in log.events):
            break
        _t.sleep(0.002)
    agent.stop_event.set()
    kinds = [k for _t1, k, _kw in log.events]
    assert not called, called
    assert "agent_failed" not in kinds, [e for e in log.events if e[1] == "agent_failed"]
    assert {"t10_ready", "takeoff", "t10_land", "t10_landed"} <= set(kinds), kinds
    assert "t10_cpa_brake" not in kinds
    assert worst < 3.0, worst                  # it flew the streamed track
    assert medium.summary()["unicast_messages"]["TRACK"]["delivered"] >= 10
