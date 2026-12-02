"""T12 part A (T10 Review 3 item 1b): why a drone fell 8 m behind its track, removed in the plan."""
import numpy as np

from mission.tools import t10_dry_run as D


def _conductor(sets=()):
    return D.build(list(sets))


def test_tired_surveyors_climb_home_stays_under_the_speed_cap():
    """T12-4: line speed (9.5 m/s) plus the climb (5 m/s) was 10.7 m/s in 3D; the governor cut it
    to 10 and the drone fell behind. The track now climbs at tired_v3d_mps in 3D at most."""
    c, cfg, _ = _conductor()
    cap = float(cfg["conductor"]["tired_v3d_mps"])
    assert cap < 10.0
    name = c.sp.roster["surveyor"][3]
    H = float(np.ceil(c.t_start) + 180.0)                       # the line is at cruise speed there
    cand, _t_fix = c.home_track(name, ("surveyor", 3), H, c.free_fixes()[0])
    i0, i1 = c.i(H), c.i(H + 30.0)
    v = np.linalg.norm(np.diff(cand[i0:i1], axis=0), axis=1) / c.g.dt
    climbing = np.diff(cand[i0:i1, 2]) > 1e-6
    assert climbing.sum() >= 15 and v[climbing].max() <= cap + 0.05
    # T9's track (the cap off) really did ask for more than 10 m/s
    c0, _cfg, _ = _conductor(["conductor.tired_v3d_mps=0"])
    old, _ = c0.home_track(name, ("surveyor", 3), H, c0.free_fixes()[0])
    v0 = np.linalg.norm(np.diff(old[i0:i1], axis=0), axis=1) / c0.g.dt
    assert v0.max() > 10.0


def test_a_hairpin_is_smoothed_until_a_drone_can_fly_it():
    """T12-5: 9.5 m/s one way and straight back is still 4.8 m/s^2 after the 4 s window; where the
    smoothed track turns harder than shape_accel_mps2 the window is doubled there."""
    c, cfg, _ = _conductor()
    name = c.sp.roster["surveyor"][3]
    i0 = c.i(float(np.ceil(c.t_start) + 100.0))
    cand = c.R[name].copy()
    k = np.arange(120)
    y = np.where(k < 60, 9.5 * 0.5 * k, 9.5 * 0.5 * (120 - k))    # out for 30 s, straight back
    cand[i0:i0 + 120, 1] = cand[i0, 1] + y
    cand[i0 + 120:, 1] = cand[i0, 1]
    cand[i0:, 0] = cand[i0, 0] + 30.0          # (another lane's x: the track differs from the committed one from i0 on)
    acc = lambda tr: (np.linalg.norm(tr[i0 + 22:i0 + 100, :2] - 2 * tr[i0 + 21:i0 + 99, :2] + tr[i0 + 20:i0 + 98, :2], axis=1)
                      / c.g.dt ** 2).max()
    new = c.shape(name, cand)
    assert acc(new) <= float(cfg["conductor"]["shape_accel_mps2"]) + 0.05
    c.c = dict(c.c, shape_accel_mps2=0.0)
    assert acc(c.shape(name, cand)) > 4.0                           # (the 4 s window alone)


def test_the_inflight_planner_refuses_more_drones_than_the_owners_limit():
    """D76 / T12 Review 2 item 1: at most fleet.max_drones.inflight (30) drones in total; the
    planner refuses anything above it and says why."""
    import pytest
    from mission.conductor.geometry import build_planner
    from mission.planner import PlanError
    from mission.settings import load_config, load_params
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = load_config()
    assert cfg["fleet"]["max_drones"]["inflight"] == 30 and cfg["fleet"]["max_drones"]["two_sortie"] == 24
    params = load_params(cfg["params_file"])
    cfg["fleet"]["max_drones"]["inflight"] = 20
    with pytest.raises(PlanError, match="at most 20 drones"):
        build_planner(cfg, params, kit_manifest(24))                 # 24 drones spawned > 20 allowed
    cfg["fleet"]["max_drones"]["inflight"] = 30
    sp, spares, _ = build_planner(cfg, params, kit_manifest(24))     # within the limit: a plan is made
    assert len(sp.roster["surveyor"]) + len(sp.roster["relay"]) + len(spares) <= 30


# ---------------------------------------------------------------- T12 Review 2 item 4: losses
def _heard(c, t, skip=()):
    """Every airborne drone's heartbeat at t, on its committed track, except those in `skip`."""
    out = {}
    for n in c.names:
        if n in skip:
            continue
        p = c.R[n][c.i(t)]
        out[n] = {"t": t, "pos": tuple(float(v) for v in p), "ready": False, "landed": p[2] <= 0.5,
                  "track_seq": 1, "track_err_m": 0.0, "holding": False}
    return out


def _run_ticks(c, t0, seconds, skip=(), nobody=False):
    for k in range(int(seconds)):
        t = t0 + k
        c.tick(t, {} if nobody else _heard(c, t, skip))
    return t0 + int(seconds)


def test_a_silent_drone_is_lost_after_lost_s_and_one_spare_is_sent_to_its_place():
    """Its committed track stays reserved (a keep-out tube) until the loss is confirmed; then the
    place is vacant, exactly one job fills it, and the lost drone reserves nothing more."""
    c, cfg, _ = _conductor()
    lost_s = float(cfg["conductor"]["lost_s"])
    pos = ("surveyor", 3)
    victim = c.holder[pos]
    t0 = float(np.ceil(c.t_start) + 40.0)
    t = _run_ticks(c, t0, 3)                                          # everyone heard
    t = _run_ticks(c, t, int(lost_s) - 4, skip=(victim,))             # silent, not yet lost
    assert c.state[victim] == "work" and victim in c.silent and c.chk.tube[c.chk.idx[victim]] > 0.0
    assert pos not in c.vacant
    t = _run_ticks(c, t, 8, skip=(victim,))
    assert c.state[victim] == "lost" and victim in c.lost and pos in c.vacant and pos not in c.holder
    assert c.chk.tube[c.chk.idx[victim]] == 0.0
    assert c.R[victim][c.i(t + 60.0)][2] == 0.0                       # it reserves no air any more
    jobs = [j for j in c.jobs if j["pos"] == pos and j["state"] in ("planned", "prep", "out", "above")]
    assert len(jobs) == 1                                             # one spare per loss
    t = _run_ticks(c, t, 20, skip=(victim,))
    assert len([j for j in c.jobs if j["pos"] == pos and j["state"] != "cancelled"]) == 1
    assert victim not in c.tick(t, _heard(c, t, skip=(victim,)))      # and it is sent no more TRACKs


def test_a_gcs_radio_outage_declares_nobody_lost():
    """When most of the fleet is silent it is the GCS's own radio: nothing is declared, nobody is
    replaced; the tracks stay as committed."""
    c, cfg, _ = _conductor()
    t0 = float(np.ceil(c.t_start) + 40.0)
    t = _run_ticks(c, t0, 3)
    R0 = {n: c.R[n].copy() for n in c.names}
    t = _run_ticks(c, t, int(float(cfg["conductor"]["lost_s"])) + 8, nobody=True)
    assert not c.lost and not c.vacant
    air = [n for n in c.names if c.state[n] == "work"]
    assert all(np.allclose(c.R[n][c.i(t0):c.i(t)], R0[n][c.i(t0):c.i(t)]) for n in air)
    t = _run_ticks(c, t, 3)                                           # the radio is back
    assert not c.lost and not c.silent


def test_a_lost_drone_that_speaks_again_is_sent_home_and_the_spare_stays():
    c, cfg, _ = _conductor()
    pos = ("surveyor", 3)
    victim = c.holder[pos]
    t0 = float(np.ceil(c.t_start) + 40.0)
    t = _run_ticks(c, t0, 3)
    p_last = c.R[victim][c.i(t)].copy()
    t = _run_ticks(c, t, int(float(cfg["conductor"]["lost_s"])) + 6, skip=(victim,))
    assert c.state[victim] == "lost"
    n_jobs = len([j for j in c.jobs if j["pos"] == pos])
    for k in range(12):                                               # it speaks again, hovering where it was
        hb = _heard(c, t, skip=(victim,))
        hb[victim] = {"t": t, "pos": tuple(float(v) for v in p_last), "ready": False, "landed": False,
                      "track_seq": 1, "track_err_m": 0.0, "holding": True}
        out = c.tick(t, hb)
        t += 1
        if c.state[victim] == "home":
            break
    assert c.state[victim] == "home" and victim not in c.lost and victim in out
    assert pos not in c.holder or c.holder[pos] != victim             # it does not get its place back
    assert len([j for j in c.jobs if j["pos"] == pos]) == n_jobs      # the spare's job stays as it is


def test_a_late_lift_off_is_taken_up_by_the_pause_at_take_off_height():
    """T12-41: a lift track pauses lift_hover_s at the take-off height, then climbs; T9's lift
    (no pause) is unchanged. A drone up to lift_hover_s late is on its track when the climb goes on."""
    from types import SimpleNamespace
    from mission.swap_plan import lift_z
    old = SimpleNamespace(climb=5.0, out_alt=74.0, lift_hover=0.0, lift_hover_z=2.0)
    new = SimpleNamespace(climb=5.0, out_alt=74.0, lift_hover=4.0, lift_hover_z=2.0)
    for tau in (0.0, 0.2, 1.0, 5.0, 30.0):
        assert lift_z(old, tau) == min(74.0, 5.0 * tau)
    assert lift_z(new, 0.4) == 2.0 and lift_z(new, 4.0) == 2.0 and abs(lift_z(new, 4.4) - 2.0) < 1e-6
    assert abs(lift_z(new, 5.0) - 5.0) < 1e-9 and lift_z(new, 30.0) == 74.0
    zs = [lift_z(new, 0.1 * k) for k in range(300)]
    assert all(b >= a - 1e-9 and b - a <= 0.5 + 1e-9 for a, b in zip(zs, zs[1:]))      # never down, never over 5 m/s


def test_a_late_spares_delay_is_made_up_not_kept():
    """T12-40: a spare's track ends following its place, which never stops: a kept delay left it
    behind for ever. It is melted over a stretch the speed limit allows."""
    c, cfg, _ = _conductor(["conductor.late_never_keep=true"])
    t0 = float(np.ceil(c.t_start) + 40.0)
    t = _run_ticks(c, t0, 3)
    n = c.holder[("surveyor", 3)]
    end = c.R[n][-1].copy()
    for k in range(40):                                                # it flies 1.5 s behind its track
        hb = _heard(c, t)
        hb[n]["pos"] = tuple(float(v) for v in c.R[n][c.i(t - 1.5)])
        c.tick(t, hb)
        t += 1
    assert c.metrics.get("late_drones", 0) >= 1
    assert np.allclose(c.R[n][-1], end)                                # it ends where it should


def test_the_brake_never_stops_a_drone_in_front_of_a_faster_one_behind_it():
    """T12-43, the 3.6 m pair of the threaded run (1.5x, 448.5 s): drone 13 flies south at 9.2 m/s,
    drone 14 comes from behind to its side at 14 m/s; the gap on their plans stays above 20 m only
    while 13 flies on. The old brake stopped 13 on a misprediction. 13 must fly on; 14, for which
    stopping helps, may brake."""
    from mission.agents.follower import CpaBrake
    t, p13, v13 = 448.5, np.array([-449.6, -384.1, 74.0]), np.array([0.0, -9.2, 0.0])
    p14, v14 = np.array([-475.2, -361.5, 74.0]), np.array([7.5, -9.6, 0.0])
    path13 = [tuple(p13 + v13 * k) for k in (1, 2, 3)]
    path14 = [(-466.0, -374.0, 74.0), (-457.0, -391.0, 74.0), (-450.5, -402.0, 74.0)]
    b13, b14 = CpaBrake(20.0), CpaBrake(20.0)
    assert b13.check(t, p13, v13, [("d14", t, p14, v14, path14, 0.5)], own_path=lambda x: p13 + v13 * (x - t)) is None
    assert b13.withheld == 1
    own14 = lambda x: p14 + (np.array(path14[-1]) - p14) * min(1.0, (x - t) / 3.0)
    assert b14.check(t, p14, v14, [("d13", t, p13, v13, path13, 0.5)], own_path=own14) is not None


def test_the_brake_does_not_look_past_the_end_of_an_old_heard_path():
    """T12-43: a heartbeat 0.9 s old carries a path to 2.1 s from now; what comes after is unknown,
    not a straight line (the other drone turns away there)."""
    from mission.agents.follower import CpaBrake
    t, p, v = 10.0, np.array([0.0, 0.0, 50.0]), np.array([0.0, 0.0, 0.0])
    path = [(47.0, 0.0, 50.0), (34.0, 0.0, 50.0), (22.0, 0.0, 50.0)]           # decelerating to a stop at 22 m
    b = CpaBrake(20.0)
    assert b.check(t, p, v, [("o", t - 0.9, (60.0, 0.0, 50.0), (-13.0, 0.0, 0.0), path, 0.5)], own_path=lambda x: p) is None
    # head-on and really closing: it fires
    b2 = CpaBrake(20.0)
    assert b2.check(t, p, np.array([9.0, 0.0, 0.0]), [("o", t, (50.0, 0.0, 50.0), (-9.0, 0.0, 0.0),
                    [(41.0, 0, 50.0), (32.0, 0, 50.0), (23.0, 0, 50.0)], 0.2)],
                    own_path=lambda x: p + np.array([9.0, 0, 0]) * (x - t)) is not None


# ---------------------------------------------------------------- T12-44..46: any simulator speed
def test_plan_clock_is_transparent_without_gaps_and_resumes_where_the_drones_are():
    """T12-44: ticked every second the TRACKs pass unchanged; after a gap the plan goes on from the
    point the slowed-down drones have reached, continuously, and back to full speed."""
    from mission.agents.follower import Follower
    from mission.conductor.clock import PlanClock

    class C:
        names = ["a", "b"]
        state = {"a": "work", "b": "work"}
        takeoff = {"a": 0.0, "b": 0.0}
        t_end = 1e9
        seq = 0

        def tick(self, t, hb):
            self.seq += 1
            t0 = round(t * 2) / 2
            return {n: dict(seq=self.seq, t_start=t0, dt=0.5, arm=False, land_k=None,
                            points=np.array([[14.0 * (t0 + 0.5 * k), 0.0, 50.0] for k in range(13)])) for n in self.names}
    c = C()
    pc = PlanClock(c)
    f = Follower("a", on_ground=False)
    f.slow_tail = True
    xs, gap = [], (20.0, 33.0)                                  # the GCS stands still for 13 s
    for k in range(0, 600):
        t = 0.1 * k
        if k % 10 == 0 and not gap[0] < t < gap[1]:
            f.on_track(pc.tick(t, {n: {"t": t, "track_seq": c.seq} for n in c.names})["a"])
        pos, vel, _a, mode = f.step(t)
        xs.append(pos[0])
        if t <= 20.0:
            assert abs(pos[0] - 14.0 * t) < 1e-6 and mode == "fly"
    v = np.diff(xs) / 0.1
    assert v.min() > -0.5 and v.max() < 14.6                    # never back, never faster than planned
    assert abs(v[290:320]).max() < 0.1                          # it stood still through the gap
    assert np.abs(np.diff(v)).max() < 1.5                       # and no jump when it went on
    assert v[-20:].min() > 13.9 and pc.gaps == 1
    assert c.takeoff["a"] < -5.0                                # the battery did not stand still


def test_land_only_over_the_pad_and_a_missed_lift_is_taken_back():
    from mission.agents.follower import CpaBrake, Follower, Pilot
    f = Follower("d", on_ground=False)
    pts = np.array([[0.0, 0.0, 3.0]] * 13)
    f.on_track(dict(seq=1, t_start=0.0, dt=0.5, points=pts, arm=False, land_k=0))
    p = Pilot(f, CpaBrake(20.0))
    a = p.step(1.0, (9.0, 0.0, 19.0), (0, 0, 0), [])            # LAND is due, but it is 9 m off the pad
    assert a[0] == "fly" and np.allclose(a[1], (0.0, 0.0, 19.0))
    a = p.step(3.0, (0.5, 0.0, 19.0), (0, 0, 0), [])            # over the pad: down first
    assert a[0] == "fly" and np.allclose(a[1], (0.0, 0.0, 3.0))
    assert p.step(6.0, (0.3, 0.0, 4.0), (0, 0, 0), [])[0] == "land"
    # the conductor: a spare still on its pad long after its track left it
    c, cfg, _ = _conductor()
    t = _run_ticks(c, float(np.ceil(c.t_start) + 40.0), 3)
    n = next(m for m in c.names if c.state[m] == "ground")
    c.jobs.append(dict(pos=("surveyor", 3), H=t + 200.0, H0=t, deadline=t + 300.0, state="out", spare=n, num=99, refusals={},
                       side=1, cert_to=c.n))
    c.state[n] = "out"
    c.R[n][c.i(t - 10.0):] = (c.pad[n][0], c.pad[n][1], 40.0)
    c.sorties[n].append([t - 10.0, None])
    hb = _heard(c, t)
    hb[n] = dict(hb[n], pos=(c.pad[n][0], c.pad[n][1], 0.2), landed=False)
    c.tick(t, hb)
    assert c.state[n] == "out"                                  # late, but it may be taking off: nothing is taken back
    t += 1
    hb = _heard(c, t)
    hb[n] = dict(hb[n], pos=(c.pad[n][0], c.pad[n][1], 0.0), landed=True, lift_missed=True)
    c.tick(t, hb)
    assert c.state[n] in ("ground", "prep") and c.metrics.get("missed_lifts") == 1
    assert next(j for j in c.jobs if j["num"] == 99)["spare"] != n or c.state[n] == "prep"
    assert c.R[n][-1][2] == 0.0


def test_a_drone_heard_in_the_air_that_the_plan_has_on_its_pad_is_reserved_and_sent_home():
    """T12-46: the stray of the 1.5x threaded run (it hovered at 40 m over the pads; the next lift
    flew under it)."""
    c, cfg, _ = _conductor()
    t = _run_ticks(c, float(np.ceil(c.t_start) + 40.0), 3)
    n = next(m for m in c.names if c.state[m] == "ground")
    up = (c.pad[n][0], c.pad[n][1], 40.0)
    for k in range(8):
        hb = _heard(c, t)
        hb[n] = dict(hb[n], pos=up, landed=False)
        c.tick(t, hb)
        if k == 0:
            assert c.metrics.get("strays") == 1
            assert np.allclose(c.R[n][c.i(t + 20.0)][:2], up[:2], atol=40.0) and c.R[n][c.i(t + 8.0)][2] > 20.0
        t += 1
    assert c.state[n] in ("home", "lost") and c.R[n][c.i(t + 5.0)][2] > 5.0      # reserved air, not "on the pad"


def test_the_camera_is_on_at_the_work_height_and_off_elsewhere():
    """T12-47: no state "sweeping" exists for a drone that flies TRACKs: the height switches it."""
    from types import SimpleNamespace
    from mission.agents.follower import ConductorDrone
    det = SimpleNamespace(active=False, finished=0)
    det.finish = lambda: setattr(det, "finished", det.finished + 1)
    me = SimpleNamespace(detector=det, cfg={"survey_alt_m": 50.0, "conductor": {}}, name="d", clock=lambda: 1.0,
                         log=SimpleNamespace(event=lambda *a, **k: None))
    for z, on in ((0.2, False), (74.0, False), (57.0, False), (54.0, True), (50.0, True), (45.0, True), (40.0, False), (26.0, False)):
        ConductorDrone.camera_by_height(me, z)
        assert det.active is on, z
    assert det.finished == 1
    me.detector = None
    ConductorDrone.camera_by_height(me, 50.0)                    # a camera-free drone: nothing to do
