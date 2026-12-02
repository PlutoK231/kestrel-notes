"""T10 Review 2 (Dev 2): the CPA brake predicts along the planned paths (1b), the follower holds
instead of chasing (1c), the heartbeat's 18-byte path, and the launch with column relays (2)."""
import copy
from types import SimpleNamespace

import numpy as np
import pytest

from mission.agents.follower import CpaBrake, Follower, Pilot
from mission.messages import PATH_BYTES, as_sent, decode_path, encode_path

GCS = (-365.0, 0.0, 2.0)
# a drone flying east at 10 m/s from (0, 0) whose PLAN turns north, and one hovering at (30, 0):
# in straight lines they meet at 3 s; along the plan the closest approach is ~21.3 m (> R_SAFE 20)
TURN = [(9.0, 6.0, 20.0), (14.0, 15.0, 20.0), (16.0, 25.0, 20.0)]
HOVER = (30.0, 0.0, 20.0)


def test_heartbeat_path_is_18_bytes_and_round_trips():
    b = encode_path(TURN, GCS)
    assert len(b) == PATH_BYTES == 18
    assert np.allclose(decode_path(b, GCS), TURN, atol=0.05)
    assert as_sent([(1.04, 2.0, 3.0)] * 3, GCS)[0][0] == pytest.approx(1.0)
    with pytest.raises(ValueError):
        encode_path(TURN[:2], GCS)


def test_cpa_follows_the_heard_drones_plan_not_a_straight_line():
    b = CpaBrake(20.0)
    still = lambda x: np.array(HOVER)                       # our own plan: hover
    heard = ("a", 0.0, (0.0, 0.0, 20.0), (10.0, 0.0, 0.0), TURN, 0.4)
    assert b.check(0.0, HOVER, (0, 0, 0), [heard], own_path=still) is None
    # off its path (track_err 5 m > 3 m), no path, or not heard for over 1 s: straight line -> fires
    assert b.check(0.0, HOVER, (0, 0, 0), [heard[:5] + (5.0,)], own_path=still) is not None
    assert b.check(0.0, HOVER, (0, 0, 0), [heard[:4]], own_path=still) is not None
    late = ("a", -1.5, (-15.0, 0.0, 20.0), (10.0, 0.0, 0.0), [(-6.0, 6.0, 20.0)] * 3, 0.4)
    assert b.check(0.0, HOVER, (0, 0, 0), [late], own_path=still) is not None
    assert b.straight == 3


def test_cpa_follows_our_own_track_too():
    b = CpaBrake(20.0)
    other = ("h", 0.0, HOVER, (0.0, 0.0, 0.0), [HOVER] * 3, 0.0)
    T = np.array([[0.0, 0.0, 20.0]] + list(TURN))
    own_path = lambda x: np.array([np.interp(x, [0, 1, 2, 3], T[:, d]) for d in range(3)])
    assert b.check(0.0, (0.0, 0.0, 20.0), (10.0, 0.0, 0.0), [other], own_path=own_path) is None
    # without our plan (or when we are ourselves 4 m off it) the straight line fires
    assert b.check(0.0, (0.0, 0.0, 20.0), (10.0, 0.0, 0.0), [other]) is not None
    assert b.check(0.0, (0.0, 0.0, 20.0), (10.0, 0.0, 0.0), [other], own_path=own_path, own_err=4.0) is not None


def _moving(seq=1, v=9.0):
    pts = np.array([[v * 0.5 * k, 0.0, 47.0] for k in range(13)])
    return dict(seq=seq, t_start=0.0, dt=0.5, points=pts, arm=False, land_k=None)


def test_pilot_holds_instead_of_chasing_and_resumes_on_a_retimed_track():
    f = Follower("d", on_ground=False)
    f.on_track(_moving())
    p = Pilot(f, CpaBrake(20.0), hold_m=8.0, resume_m=4.0)
    assert p.step(1.0, (9.0 - 3.0, 0, 47), (9, 0, 0), [])[0] == "fly"          # 3 m behind: fly
    a = p.step(2.0, (18.0 - 9.0, 0, 47), (0, 0, 0), [])                       # 9 m behind: hold
    assert a[0] == "hold" and a[1] is None and p.holding and p.holds == 1
    assert p.path_for_heartbeat(2.0) is None                                  # no plan to offer while holding
    assert p.step(2.5, (18.0 - 6.0, 0, 47), (0, 0, 0), [])[0] == "hold"       # 6 m: still holding (hysteresis)
    # the conductor re-times its future from where it holds: the new TRACK starts at the drone
    pts = np.array([[9.0 + 9.0 * 0.5 * k, 0.0, 47.0] for k in range(13)])
    f.on_track(dict(seq=2, t_start=3.0, dt=0.5, points=pts, arm=False, land_k=None))
    a = p.step(3.0, (9.5, 0, 47), (0, 0, 0), [])
    assert a[0] == "fly" and not p.holding
    path = p.path_for_heartbeat(3.0)
    assert np.allclose(path, [[18.0, 0, 47], [27.0, 0, 47], [36.0, 0, 47]])


def test_launch_flies_three_column_relays():
    from mission.agents.follower import ConductorDrone
    from mission.conductor.columns import launch_columns
    from mission.mission_plan import plan_mission
    from mission.settings import load_config, load_params
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = copy.deepcopy(load_config())
    cfg["conductor"]["relays"] = "columns"
    plan = plan_mission(cfg, load_params(cfg["params_file"]), kit_manifest(24), cfg["mission"]["extent_override"])
    fourth = plan.name_of("relay", 3)
    n_launch = len(plan.launch_order)
    assert launch_columns(plan, cfg) == [fourth]
    assert sorted(k for kind, k in plan.roles.values() if kind == "relay") == [0, 1, 2] and plan.n_relays == 3
    assert fourth in plan.spares and fourth not in plan.launch_order and len(plan.launch_order) == n_launch - 1
    assert all(fourth not in g for g in plan.launch_groups) and fourth not in plan.chain
    # each relay flies out to its column (the line rests at y = 0 before START)
    cols = list(zip(cfg["conductor"]["columns_x"], cfg["conductor"]["columns_y_frac"]))
    for k in range(3):
        me = SimpleNamespace(_columns=[(float(x), float(f)) for x, f in cols], role="relay", index=k)
        assert ConductorDrone.slot_xy(me) == (float(cols[k][0]), 0.0)


def _braked_run(stop_after=90.0):
    """Seed 4, columns: lane 4's surveyor braked for 5 s, 20 s into the run (harness, follower,
    governor, fake autopilot, the real conductor)."""
    from mission.tools import t10_dry_run as D
    c, cfg, params = D.build(["conductor.relays=columns"])
    t0 = float(np.ceil(c.t_start) + 30.0)
    name = c.sp.roster["surveyor"][4]
    r = D.run(c, cfg, params, seed=4, start_at=t0, stop_at=t0 + stop_after, brakes=[(name, t0 + 20.0, 5.0)])
    return c, r, name, t0


@pytest.fixture(scope="module")
def braked():
    return _braked_run()


def test_braked_drone_holds_and_never_chases(braked):
    """Review 2 item 1c (the follower's part): after a 5 s brake the drone is far behind its track;
    it holds where it is (no chase) and nothing is ever commanded above 10 m/s."""
    c, r, name, t0 = braked
    k = r["names"].index(name)
    assert r["counters"]["forced_brakes"] == 50                   # 5 s at 10 Hz
    assert any(e[1] == name[-2:] for e in r["counters"]["hold_events"])
    assert r["counters"]["gov_max_cmd_3d_mps"] <= 10.0 + 1e-6
    v = np.linalg.norm(np.diff(r["hist"][:, k, :], axis=0), axis=1) / r["dt"]
    assert v.max() <= 10.5                                        # the autopilot's own overshoot only


@pytest.mark.xfail(reason="needs Dev 1's emergency override (Review 2 item 1b). Measured: the conductor re-times "
                          "the held drone once (3 s, at 444 s), but only after the 6 s already streamed; by then "
                          "it has stood still 6 s more, so it is again 60-260 m behind and holds until the line "
                          "comes back (~60 s). A re-time must start NOW from where the drone holds. (Also a "
                          "22.8 m pair of two spares, unrelated to the brake.)",
                   strict=False)
def test_braked_drone_is_back_on_a_retimed_track_and_nobody_under_24_m(braked):
    c, r, name, t0 = braked
    k = r["names"].index(name)
    E, A = r["err"], r["act"]
    back = [i for i in range(len(E)) if r["t0"] + (i + 1) * r["dt"] > t0 + 26.0 and A[i, k] == 1 and E[i, k] < 4.0]
    assert back, "never back on its track"
    H = r["hist"]
    air = H[:, :, 2] > 1.0
    d = np.linalg.norm(H[:, :, None, :] - H[:, None, :, :], axis=3)
    d[:, np.arange(len(r["names"])), np.arange(len(r["names"]))] = np.inf
    d = np.where(air[:, :, None] & air[:, None, :], d, np.inf)
    assert d.min() >= 24.0


def test_conductor_drone_hears_the_others_paths():
    """heard() turns the heartbeat table into the CPA brake's input (it once failed on a missing
    import, in the first full mission with column relays)."""
    from mission.agents.base import NeighbourTable
    from mission.agents.follower import ConductorDrone
    table = NeighbourTable(3.0)
    hb = dict(pos=(1.0, 2.0, 30.0), vel=(5.0, 0.0, 0.0), clock=10.0, role="surveyor", slot=0, state="sweeping",
              seq=1, extra=dict(path=TURN, track_err_m=0.4))
    table.update("other", hb, 10.1)
    table.update("me", dict(hb, extra={}), 10.1)
    table.update("GCS", dict(hb, extra={}), 10.1)
    me = SimpleNamespace(name="me", table=table)
    assert ConductorDrone.heard(me) == [("other", 10.0, (1.0, 2.0, 30.0), (5.0, 0.0, 0.0), TURN, 0.4)]


def test_conductor_mode_flies_the_v_corridor():
    """run.py's conductor mode fences the V (D55), not the +-21 m strip: the column relay at
    x = -278 rides out to y = 0.30 x the line's y, past 21 m."""
    from mission.run import conductor_mode_cfg
    from mission.safety import corridor_shape, fence_from_config
    from mission.settings import load_config
    cfg = conductor_mode_cfg(copy.deepcopy(load_config()))
    assert cfg["mission"]["mode"] == "conductor" and corridor_shape(cfg) == "v"
    assert fence_from_config(cfg).inside(-278.0, -30.0, 0.0)


def test_pilot_follows_a_late_climb_instead_of_holding():
    """T10-P-12: a drone 9 m below its climbing TRACK (it left the pad late) keeps climbing; only a
    horizontal error over hold_m stops it."""
    pts = np.array([[0.0, 0.0, 5.0 * 0.5 * k] for k in range(13)])
    f = Follower("d", on_ground=False)
    f.on_track(dict(seq=1, t_start=0.0, dt=0.5, points=pts, arm=False, land_k=None))
    p = Pilot(f, CpaBrake(20.0), hold_m=8.0, resume_m=4.0)
    a = p.step(3.0, (0.0, 0.0, 15.0 - 9.0), (0, 0, 5.0), [])
    assert a[0] == "fly" and a[4] == pytest.approx(9.0) and not p.holding
    assert p.step(3.0, (9.0, 0.0, 15.0), (0, 0, 0), [])[0] == "hold"
