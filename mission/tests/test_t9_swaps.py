"""
Task T9 (in-flight battery swaps): unit tests for mission/swaps.py (the shared line model and
the rider law) and mission/swap_plan.py (the pre-flight swap schedule).

The rider law is what a spare (on its way out) and a tired drone (on its way home) fly while
the line keeps sweeping. It must: never command more than 10 m/s, stay inside the fence,
stay within radio range of the line (|y - line y| small while over the forest), and arrive.
"""

import math

import pytest

from mission.mission_plan import plan_mission
from mission.settings import load_config, load_params
from mission.swaps import Line, Rider, SwapCfg, ride
from mission.tools.t6a_dry_run import kit_manifest


@pytest.fixture(scope="module")
def world():
    cfg = load_config()
    params = load_params(cfg["params_file"])
    man = kit_manifest(14)
    plan = plan_mission(cfg, params, man)
    sc = SwapCfg(cfg, params)
    line = Line(plan, 400.0, horizon_s=1200.0)
    return cfg, params, plan, sc, line


def test_line_rests_before_start_and_follows_the_schedule(world):
    _cfg, _params, plan, _sc, line = world
    assert line.yv(100.0) == (0.0, 0.0)
    ref = line.sched.ref(37.3)
    y, vy = line.yv(400.0 + 37.3)
    assert abs(y - ref[1]) < 0.05 and abs(vy - ref[3]) < 0.05


def _check_ride(world, mode, t, x, y, x_goal, delay=0.0, vy=0.0):
    _cfg, _params, plan, sc, line = world
    r = Rider(sc, line, mode, t, x, y, x_goal, delay, 0.0, vy)
    worst_band, worst_depth, worst_v = 0.0, math.inf, 0.0
    steps = 0
    while not r.done:
        r.step(0.1)
        steps += 1
        assert steps < 9000, f"{mode} ride from {t} did not finish"
        worst_v = max(worst_v, math.hypot(r.vx, r.vy))
        worst_depth = min(worst_depth, plan.fence.depth(r.x, r.y))
        if r.x > -230.0:                         # over the forest: near the line (radio)
            worst_band = max(worst_band, abs(r.y - line.y(r.t)))
    return r, worst_band, worst_depth, worst_v


@pytest.mark.parametrize("lane", [0, 4, 8])
@pytest.mark.parametrize("t_start", [480.0, 503.0, 531.0])
def test_ride_out_arrives_trailing_inside_fence_near_line(world, lane, t_start):
    cfg, _params, plan, sc, line = world
    delay = sc.trail_m / sc.v
    r, band, depth, vmax = _check_ride(world, "out", t_start, sc.exit_x, sc.exit_y, plan.lane_x[lane], delay)
    assert r.phase == "trail"
    assert abs(r.x - plan.lane_x[lane]) < 1.0
    assert abs(r.y - line.y(r.t - delay)) < 1.0
    assert vmax <= 10.0 + 1e-9                   # D48 g: never command more than 10 m/s
    assert depth >= 2.0                          # inside the fence with room to spare
    assert band <= 75.0                          # within radio range of the line's drones


@pytest.mark.parametrize("lane", [0, 4, 8])
@pytest.mark.parametrize("t_start", [470.0, 499.0, 522.0])
def test_ride_home_reaches_the_corridor_inside_fence_near_line(world, lane, t_start):
    cfg, _params, plan, sc, line = world
    y0, vy0 = line.yv(t_start)
    r, band, depth, vmax = _check_ride(world, "home", t_start, plan.lane_x[lane], y0, sc.west_x, vy=vy0)
    assert r.phase == "done"
    assert abs(r.x - sc.exit_x) < 1.5 and abs(r.y) <= sc.exit_y + 0.5
    assert vmax <= 10.0 + 1e-9
    assert depth >= 2.0
    assert band <= 75.0


def test_ride_helper_raises_when_it_cannot_arrive(world):
    from mission.planner import PlanError
    _cfg, _params, plan, sc, line = world
    with pytest.raises(PlanError):
        ride(sc, line, "out", 480.0, sc.exit_x, sc.exit_y, plan.lane_x[8], max_s=5.0)


# ---------------------------------------------------------------------------------------------
# The swap planner (mission/swap_plan.py)
# ---------------------------------------------------------------------------------------------
import json
import os

FIXTURE = os.path.join(os.path.dirname(__file__), "fixtures", "t9_schedule.json")


@pytest.fixture(scope="module")
def planner():
    """A SwapPlanner for the kit's 24-drone layout, the formation taking off from t = 0.
    The Review 1 design (the saved schedule 159 was planned with it): the relay handover by
    insertion (T9-7) and the +-21 m strip. Rev 2 (beside, the V) is in test_t9_rev2.py."""
    from mission.mission_plan import _kit_grid
    from mission.swap_plan import SwapPlanner
    cfg = load_config()
    cfg["swaps"] = dict(cfg["swaps"], relay_handover="insert", sep_margin_m=3.0)
    params = load_params(cfg["params_file"])
    man = kit_manifest(24)
    plan = plan_mission(cfg, params, man)
    tl = plan.sorties["timeline"]
    takeoff = {n: t for n, t in tl["s1"]["takeoff_rel"].items()}
    roster = {"surveyor": {}, "relay": {}}
    for n, (k, i) in plan.roles.items():
        roster[k][i] = n
    spares = {v["name"]: ("surveyor", tuple(v["spawn"]["enu"][:2])) for v in man["vehicles"]
              if v["name"] not in plan.roles}
    end_t = cfg["mission"]["last_marker_s"] + tl["cycle_s"]
    sp = SwapPlanner(plan, cfg, params, roster, takeoff, spares, tl["s1"]["start_rel"], end_t, _kit_grid(man),
                     busy_until=max(takeoff.values()) + 30.0, failure_spares=[])
    return sp, plan, cfg, params, man


def test_deadline_is_takeoff_plus_cap_minus_trip_home_minus_reserve(planner):
    sp, plan, cfg, params, _man = planner
    cap = cfg["mission"]["plan_fraction"] * params["T_MAX_BATTERY"] * 60.0
    d = sp.deadline("surveyor", 8, 100.0)
    assert abs(d - (100.0 + cap - sp.home_time("surveyor", 8) - 30.0)) < 1e-6
    # the trip home is the worst over a whole cycle: never shorter than the climb to 70 m + landing
    assert sp.home_time("surveyor", 8) > sp.home_time("relay", 0) > 50.0


def test_one_surveyor_handover_keeps_rsafe_and_lands_on_its_pad(planner):
    """A lone beside-handover on lane 4 (no other jobs): the spare's and the tired drone's flights
    keep R_SAFE + margin from every working drone and from each other."""
    import math as _m
    sp, plan, _cfg, _params, _man = planner
    sc = sp.sc
    pad = (-374.0, -15.0)
    H = sp.t0 + 300.0
    side = sp.side_offsets(4)[0]
    tr, info = sp.spare_surveyor_track("S", 4, pad, H - 220.0, H, 0.0, side)
    assert info["arrive_t"] is not None and info["arrive_t"] < info["down_t"]
    ttr, tinfo = sp.tired_surveyor_track("T", 4, H, (-374.0, 15.0))
    skips = [(sp.slot_index("surveyor", 4), sp.grid.i(H), sp.grid.i(info["close_t"]) + 1)]
    d, where = sp.check_tracks([tr, ttr], [], skips, [])
    assert d >= sc.r_safe + sc.margin_m, where
    assert _m.dist(ttr.xyz[-1][:2], (-374.0, 15.0)) < 0.5 and ttr.xyz[-1][2] < 0.5


def test_relay_insertion_only_when_the_chain_is_long(planner):
    """5 relays fit with >= relay_room_m between them only with the line well away from y = 0."""
    import numpy as np
    sp, plan, _cfg, _params, _man = planner
    i_mid = int(np.argmin(np.abs(sp.ly[sp.grid.i(sp.t0 + 10):]))) + sp.grid.i(sp.t0 + 10)   # line at y ~ 0
    i_far = int(np.argmax(np.abs(sp.ly)))                                                   # at a turn row
    gaps = lambda i: np.linalg.norm(np.diff(sp.rel[5][i], axis=0), axis=1).min()
    assert gaps(i_mid) < sp.sc.relay_room_m <= gaps(i_far)


@pytest.mark.skipif(not os.path.exists(FIXTURE), reason="no saved T9 schedule yet")
def test_saved_schedule_rebuilt_independently_passes_every_check(planner):
    """Task 5.1: the planner's schedule keeps R_SAFE between every pair of airborne drones at every
    moment (and radio, pads, pad use <= 70 %, battery, deadlines, every position always held),
    rebuilt from its recorded times without the search."""
    from mission.swap_plan import Job
    sp, *_ = planner
    data = json.load(open(FIXTURE))
    jobs = []
    for r in data["jobs"]:
        r = dict(r)
        r["pad_from"], r["land_pad"] = tuple(r["pad_from"]), tuple(r["land_pad"])
        jobs.append(Job(**r))
    # (T9-99: the saved fixture was made before the lane-ahead rule: check it under the rules it was
    # made with - every other check unchanged - and report the new rule separately)
    # (T9-109: the same for the hold rule that replaced it; T9-111: and no wait at the exit)
    # (T9-112: and the take-off overhead of then, the mission's 8 s)
    # (timing feedback, 29 Nov: and the pad model and trip home of then - no column_ops, no home_extra_s)
    # (D64: and the climb rate and battery swap of then, mission.climb_mps 2.5 and mission.swap_s 120)
    keep = (sp.sc.lane_ahead_m, sp.sc.lane_rule, sp.sc.ride_slack_s, sp.sc.overhead, sp.sc.column_ops, sp.sc.home_extra_s,
            sp.sc.climb, sp.sc.swap_s)
    try:
        sp.sc.lane_ahead_m, sp.sc.lane_rule, sp.sc.ride_slack_s = None, "strip", 0.0
        sp.sc.overhead = float(sp.cfg["mission"]["takeoff_overhead_s"])
        sp.sc.column_ops, sp.sc.home_extra_s = False, 0.0
        sp.sc.climb, sp.sc.swap_s = float(sp.cfg["mission"]["climb_mps"]), float(sp.cfg["mission"]["swap_s"])
        res = sp.verify(jobs)
    finally:
        (sp.sc.lane_ahead_m, sp.sc.lane_rule, sp.sc.ride_slack_s, sp.sc.overhead, sp.sc.column_ops,
         sp.sc.home_extra_s, sp.sc.climb, sp.sc.swap_s) = keep
    bad = {k: v for k, v in res.items() if not v.get("pass")}
    assert not bad, bad
    assert res["separation"]["min_m"] >= sp.sc.r_safe
    assert res["pad_use"]["max"] <= 0.7


# ---------------------------------------------------------------------------------------------
# Review 1 item 1 (D51 clarified): a pad is occupied only while its drone is low
# ---------------------------------------------------------------------------------------------
@pytest.fixture
def low_only(planner):
    """Review 1 item 1's pad model (low only): the planner without timing.column_ops (29 Nov)."""
    sp = planner[0]
    keep = sp.sc.column_ops
    sp.sc.column_ops = False
    yield planner
    sp.sc.column_ops = keep


def test_takeoff_occupies_the_pad_only_from_lift_off_to_rsafe_plus_1(low_only):
    sp, *_ = low_only
    sc = sp.sc
    H = sp.t0 + 300.0
    a, b = sp.takeoff_op(H - 220.0)
    assert abs(a - (H - 220.0 + sc.overhead)) < 1e-9                 # arming on the ground: parked, not counted
    assert abs(b - a - (sc.r_safe + 1.0) / sc.climb) < 1e-9       # lift-off to R_SAFE + 1 m only
    # the planned spare's flight is really at R_SAFE + 1 m when the occupation ends
    pad = (-374.0, -15.0)
    tr, _info = sp.spare_surveyor_track("S", 4, pad, H - 220.0, H, 0.0, sp.side_offsets(4)[0])
    z_end = tr.xyz[sp.grid.i(b) - tr.i0][2]
    assert abs(z_end - sc.low_z) < sc.climb * sp.grid.dt + 1e-6


def test_landing_occupies_the_pad_only_below_rsafe_plus_1(low_only):
    sp, *_ = low_only
    sc = sp.sc
    H = sp.t0 + 300.0
    ttr, tinfo = sp.tired_surveyor_track("T", 4, H, (-374.0, 15.0))
    assert tinfo["down_t"] < tinfo["low_t"] < tinfo["land_t"]
    z_low = ttr.xyz[sp.grid.i(tinfo["low_t"]) - ttr.i0][2]
    assert abs(z_low - sc.low_z) < 1.5                            # the track is at R_SAFE + 1 m then
    # far shorter than the whole descent from 70 m that the old rule counted (~54 s per handover)
    assert tinfo["land_t"] - tinfo["low_t"] < 0.7 * (tinfo["land_t"] - tinfo["down_t"])
    assert (sp.takeoff_op(0.0)[1] - sp.takeoff_op(0.0)[0]) + (tinfo["land_t"] - tinfo["low_t"]) < 30.0


# ---------------------------------------------------------------------------------------------
# Review 1 item 2 (option b): a planned crossing does not wake the safety hold
# ---------------------------------------------------------------------------------------------
def _hold(own, ov, other, hv, cpa):
    from mission.safety import braking_conflict
    return braking_conflict(own, ov, ov, {"o": tuple(other) + tuple(hv)}, 20.0, 2.5, 3.0, 5.5, 2.0,
                            lambda *_: False, reaction_s=0.5, cpa_horizon_s=cpa, cpa_margin_m=2.0)


def test_crossing_that_stays_clear_of_rsafe_does_not_wake_the_hold():
    """First dry run (857 s): a rider at 45 m and a relay climbing out ~38 m away; the old hold
    fired (R_SAFE + v^2/2a + margin), although the two never came within R_SAFE + 3 m."""
    rider, rider_v = (0.0, 0.0, 45.0), (8.0, 0.0, 0.0)
    relay, relay_v = (20.0, 23.0, 35.0), (0.0, 0.0, 2.5)        # 32.1 m away, ahead and to the side
    assert _hold(rider, rider_v, relay, relay_v, None) is not None          # the old hold fires
    assert _hold(rider, rider_v, relay, relay_v, 8.0) is None              # closest approach 23.3 m: no hold


def test_closing_head_on_still_holds_and_the_close_floor_always_applies():
    me, v = (0.0, 0.0, 45.0), (8.0, 0.0, 0.0)
    # head-on along the same line: closest approach 0 m -> a hold, as before
    assert _hold(me, v, (35.0, 0.0, 45.0), (0.0, 0.0, 0.0), 8.0) is not None
    # already inside the close floor (R_SAFE + 3 + closing x 0.5): a hold whatever the closest approach
    c = _hold(me, v, (3.0, 21.0, 45.0), (0.0, 0.0, 0.0), 8.0)
    assert c is not None                                         # 21.2 m < floor: a hold whatever the CPA


def test_closest_approach():
    from mission.safety import closest_approach
    assert abs(closest_approach((10.0, 0.0, 0.0), (0.0, 0.0, 0.0), 5.0) - 10.0) < 1e-9
    assert abs(closest_approach((10.0, 5.0, 0.0), (-2.0, 0.0, 0.0), 10.0) - 5.0) < 1e-9
    assert abs(closest_approach((10.0, 5.0, 0.0), (-2.0, 0.0, 0.0), 2.0) - math.hypot(6.0, 5.0)) < 1e-9
    assert abs(closest_approach((10.0, 0.0, 0.0), (2.0, 0.0, 0.0), 5.0) - 10.0) < 1e-9    # moving apart


def test_climbing_relay_brakes_only_for_its_own_motion():
    """T9-17: a relay climbing out (2.5 m/s up) with a spare flying toward it at 8 m/s, 30 m away:
    the normal hold fires (closing ~10 m/s); with own_closing_only it does not (its own part is
    tiny) - holding still would not help against the spare, whose own hold brakes it."""
    from mission.safety import braking_conflict
    me, v = (0.0, 0.0, 25.0), (0.0, 0.0, 2.5)
    other = {"s": (28.0, 0.0, 36.0, -8.0, 0.0, 0.0)}
    args = (me, v, v, other, 20.0, 2.5, 3.0, 5.5, 2.0, lambda *_: False)
    assert braking_conflict(*args, reaction_s=0.5) is not None
    assert braking_conflict(*args, reaction_s=0.5, own_closing_only=True) is None
    # ... but anything inside R_SAFE + margin still holds
    close = {"s": (20.0, 0.0, 30.0, -8.0, 0.0, 0.0)}
    assert braking_conflict(me, v, v, close, 20.0, 2.5, 3.0, 5.5, 2.0, lambda *_: False, reaction_s=0.5,
                            own_closing_only=True) is not None


# ---------------------------------------------------------------------------------------------
# Review 1 item 3b: degrade (the line closes up / the chain goes to 3) instead of running a
# battery past 0.9 x T_MAX when no spare can be in time
# ---------------------------------------------------------------------------------------------
def _stub_gcs(lanes, relays, jobs):
    import types
    from mission.agents.swap_gcs import SwapGcs
    ev = []
    g = types.SimpleNamespace(lanes=dict(lanes), relays=dict(relays), jobs=jobs, lost=set(), team=None,
                              degrades=[], pad_now={}, shift=0.0, real_takeoff={},
                              sc=types.SimpleNamespace(cap_s=1080.0, degrade_margin_s=10.0),
                              log=types.SimpleNamespace(event=lambda t, k, **kw: ev.append((k, kw))))
    g.holder = lambda kind, pos: SwapGcs.holder(g, kind, pos)
    g.hard_leave_t = lambda j: SwapGcs.hard_leave_t(g, j)
    g._landing_pad = lambda j, tired: (-356.0, 9.0)
    g._roster_changed = lambda now, why: ev.append(("roster", why))
    g.name = "GCS"
    return g, ev, (lambda j, now: SwapGcs.degrade(g, j, now))


def _job(num, kind, pos, status="planned"):
    return {"num": num, "kind": kind, "pos": pos, "status": status, "spare": f"sp{num}",
            "tired_takeoff_t": 100.0, "handover_t": 1000.0, "land_t": 1100.0}


def test_hard_leave_time_lands_within_the_cap():
    g, _ev, _deg = _stub_gcs({}, {}, [])
    from mission.agents.swap_gcs import SwapGcs
    j = _job(1, "surveyor", 3)
    # take-off 100 + cap 1080 - trip home 100 - margin 10
    assert abs(SwapGcs.hard_leave_t(g, j) - 1070.0) < 1e-9


def test_degrade_surveyor_closes_the_line_up_and_jobs_follow_their_drones():
    lanes = {i: f"S{i}" for i in range(9)}
    jobs = [_job(1, "surveyor", 3), _job(2, "surveyor", 3), _job(3, "surveyor", 5), _job(4, "surveyor", 1),
            _job(5, "relay", 2)]
    g, ev, degrade = _stub_gcs(lanes, {0: "R0", 1: "R1", 2: "R2", 3: "R3"}, jobs)
    degrade(jobs[0], 1050.0)
    assert jobs[0]["status"] == "handed" and jobs[0]["handover"]["frm"] == "S3" and jobs[0]["handover"]["to"] is None
    # lanes east of 3 moved one lane west; the east-most lane is uncovered
    assert [g.lanes[i] for i in range(9)] == ["S0", "S1", "S2", "S4", "S5", "S6", "S7", "S8", None]
    assert jobs[1]["status"] == "dropped"                       # the given-up chain
    assert jobs[2]["pos"] == 4 and jobs[2]["status"] == "planned"   # S5's next relief: now lane 4
    assert jobs[3]["pos"] == 1                                  # west of the gap: unchanged
    assert jobs[4]["pos"] == 2                                  # relay jobs untouched
    assert any(k == "degrade" for k, _ in ev)


def test_degrade_relay_drops_its_key_so_the_chain_goes_to_three():
    """(T9-104: the key is dropped once the old relay has climbed out, not at the degrade itself;
    the chain still ends at 3 relays.)"""
    from mission.agents.swap_gcs import SwapGcs
    jobs = [_job(1, "relay", 1), _job(2, "relay", 1), _job(3, "relay", 2)]
    g, _ev, degrade = _stub_gcs({i: f"S{i}" for i in range(9)}, {0: "R0", 1: "R1", 2: "R2", 3: "R3"}, jobs)
    degrade(jobs[0], 1050.0)
    g.st = lambda n: "riding_home"                              # R1 has climbed out
    SwapGcs._degraded_step(g, jobs[0], "R1", 1060.0)
    assert sorted(g.relays) == [0, 2, 3] and jobs[0]["handover"]["frm"] == "R1"
    assert jobs[1]["status"] == "dropped" and jobs[2]["status"] == "planned"
    assert jobs[0]["status"] == "done"


def test_degrade_relay_keeps_its_key_while_the_old_relay_climbs_out():
    """T9-104 (b009 s1/s3, 1,018 s: relay 1 re-spaced into relay 0's place while relay 0 was still
    climbing out, 17.2 m): the given-up relay's key stays on the roster (its neighbours keep
    their spacing) while it is on station or 'leaving'; it goes when the relay is above the layers."""
    from mission.agents.swap_gcs import SwapGcs
    jobs = [_job(1, "relay", 0)]
    g, ev, degrade = _stub_gcs({i: f"S{i}" for i in range(9)}, {0: "R0", 1: "R1", 2: "R2", 3: "R3"}, jobs)
    degrade(jobs[0], 1018.0)
    assert g.relays[0] == "R0" and jobs[0]["status"] == "handed"
    for state in ("on_station", "leaving"):
        g.st = lambda n, s=state: s
        SwapGcs._degraded_step(g, jobs[0], "R0", 1020.0)
        assert g.relays[0] == "R0" and jobs[0]["status"] == "handed"     # still counted, not done
    g.st = lambda n: "riding_home"
    SwapGcs._degraded_step(g, jobs[0], "R0", 1030.0)
    assert 0 not in g.relays and jobs[0]["status"] == "done"
    assert any(k == "roster" and "key dropped" in why for k, why in ev)


def test_degrade_relay_lost_drops_its_key():
    """T9-104: a given-up relay that is lost on its way out does not keep its key forever."""
    from mission.agents.swap_gcs import SwapGcs
    jobs = [_job(1, "relay", 2)]
    g, _ev, degrade = _stub_gcs({}, {0: "R0", 1: "R1", 2: "R2", 3: "R3"}, jobs)
    degrade(jobs[0], 1018.0)
    g.st = lambda n: "leaving"
    g.lost.add("R2")
    SwapGcs._degraded_step(g, jobs[0], "R2", 1021.0)
    assert sorted(g.relays) == [0, 1, 3] and jobs[0]["status"] == "done"



def test_hard_leave_time_uses_the_holders_real_takeoff():
    """T9-52: after repairs the drone holding a position is not always the planned one - its REAL
    take-off time (seen by the GCS) sets the hard time."""
    from mission.agents.swap_gcs import SwapGcs
    g, _ev, _deg = _stub_gcs({3: "S3"}, {}, [])
    j = _job(1, "surveyor", 3)
    g.real_takeoff["S3"] = 160.0
    # real take-off 160 + cap 1080 - trip home 100 - margin 10
    assert abs(SwapGcs.hard_leave_t(g, j) - 1130.0) < 1e-9


# ---------------------------------------------------------------------------------------------
# T9-55: the take-off climb above takeoff_guard_z_m is ours, with the safety hold on
# ---------------------------------------------------------------------------------------------
def _stub_swap_drone(state, z):
    import types
    from mission.agents.swap import SwapDrone
    cfg = load_config()
    sc = SwapCfg(cfg, load_params(cfg["params_file"]))
    calls = []

    class FakeAP:
        def telemetry(self):
            return types.SimpleNamespace(x=0.0, y=0.0, z=z)

        def set_guided(self):
            calls.append(("guided",)); return True

        def arm(self):
            calls.append(("arm",)); return True

        def takeoff(self, h):
            calls.append(("takeoff", h)); return True

        def point_camera_down(self):
            calls.append(("camera",)); return True

    dr = types.SimpleNamespace(drone=FakeAP(), sc=sc, state=state, pad=(-356.0, 9.0), k=1, packs=["p"], holds=0,
                               plan=types.SimpleNamespace(out_alt=sc.out_alt), mcfg={"climb_mps": 2.5},
                               name="me", clock=lambda: 0.0,
                               log=types.SimpleNamespace(event=lambda *a, **k: None))
    dr.conflict = lambda xyz, quiet=False: None
    dr.set_state = lambda s, **kw: calls.append(("state", s))
    dr.step = lambda r: r
    dr.vertical = lambda zz, speed: calls.append(("vertical", zz, speed))
    return SwapDrone, dr, calls


def test_takeoff_autopilot_climb_stops_low_and_the_rest_is_guarded():
    SwapDrone, dr, calls = _stub_swap_drone("ground", 0.2)
    SwapDrone._guarded_takeoff(dr)
    assert ("takeoff", dr.sc.takeoff_guard_z_m) in calls
    assert dr.sc.takeoff_guard_z_m < 10.0
    # the climb on to 45 m goes through vertical() (the governor and the safety hold)
    assert ("vertical", dr.sc.out_alt, 2.5) in calls
    assert calls.index(("takeoff", dr.sc.takeoff_guard_z_m)) < calls.index(("vertical", dr.sc.out_alt, 2.5))


def test_a_drone_still_taking_off_yields_to_one_flying_at_45m():
    import types
    SwapDrone, dr, _calls = _stub_swap_drone("taking_off", 30.0)
    above = types.SimpleNamespace(state="job_out", z=45.0)
    assert SwapDrone.yield_priority(dr, "other", above) is True
    SwapDrone, dr, _calls = _stub_swap_drone("job_out", 45.0)
    climber = types.SimpleNamespace(state="taking_off", z=30.0)
    assert SwapDrone.yield_priority(dr, "other", climber) is False


# ---------------------------------------------------------------------------------------------
# T9-56: the hold judges our velocity one reaction time ahead at our measured acceleration
# ---------------------------------------------------------------------------------------------
def test_braking_check_counts_the_speed_we_will_have_when_speeding_up():
    from mission.safety import braking_conflict
    apron = lambda *p: False
    other = {"B": (0.0, 28.0, 70.0, 0.0, 0.0, 0.0)}          # 28 m ahead, at rest
    args = ((0.0, 0.0, 70.0), (0.0, 4.0, 0.0), (0.0, 4.0, 0.0), other, 20.0, 2.5, 3.0, 6.0, 3.0, apron)
    # 4 m/s now: limit 20 + 3 + 4 x 1 + 16 / 5 = 30.2 m -> already a hold at 28 m; at 3 m/s not
    slow = ((0.0, 0.0, 70.0), (0.0, 3.0, 0.0), (0.0, 3.0, 0.0)) + args[3:]
    assert braking_conflict(*slow, reaction_s=1.0) is None
    # ... but speeding up at 3 m/s^2: 6 m/s one second ahead -> 20 + 3 + 6 + 7.2 = 36.2 m
    assert braking_conflict(*slow, reaction_s=1.0, ahead_vel=(0.0, 6.0, 0.0)) is not None
    # slowing down (ahead velocity lower) never makes it looser than now
    assert braking_conflict(*args, reaction_s=1.0, ahead_vel=(0.0, 1.0, 0.0)) is not None


def test_ahead_velocity_from_own_telemetry_and_off_by_default():
    import types
    from mission.agents.flight import MissionDrone
    vel = [(0.0, 2.0, 0.0)]
    d = types.SimpleNamespace(accel_ahead_s=1.0, cfg={"accel_mps2": 2.5}, own_velocity=lambda: vel[0])
    assert MissionDrone._ahead_velocity(d, 10.0) is None          # one sample: no estimate yet
    vel[0] = (0.0, 3.5, 0.0)
    v = MissionDrone._ahead_velocity(d, 10.5)                       # 3 m/s^2 along y
    assert abs(v[1] - 6.5) < 1e-9 and abs(v[0]) < 1e-9
    vel[0] = (0.0, 13.5, 0.0)                                       # absurd jump: capped at 2 x 2.5
    v = MissionDrone._ahead_velocity(d, 11.0)
    assert v[1] <= 13.5 + 5.0 + 1e-9
    off = types.SimpleNamespace(cfg={"accel_mps2": 2.5}, own_velocity=lambda: (0.0, 5.0, 0.0))
    assert MissionDrone._ahead_velocity(off, 1.0) is None          # T7r2 drones: unchanged


def test_ahead_velocity_only_for_the_listed_role_and_state():
    """T9-178 (b025): the look-ahead can be limited to relays on station."""
    import types
    from mission.agents.flight import MissionDrone
    vel = [(0.0, 2.0, 0.0)]
    d = types.SimpleNamespace(accel_ahead_s=1.0, cfg={"accel_mps2": 2.5}, own_velocity=lambda: vel[0],
                              accel_ahead_only={("relay", "on_station")}, role="spare", state="riding_out")
    MissionDrone._ahead_velocity(d, 10.0)
    vel[0] = (0.0, 3.5, 0.0)
    assert MissionDrone._ahead_velocity(d, 10.5) is None              # (a spare riding out: off)
    d.role, d.state = "relay", "on_station"
    vel[0] = (0.0, 2.0, 0.0)
    assert MissionDrone._ahead_velocity(d, 11.0) is None              # (first sample after it came on)
    vel[0] = (0.0, 3.5, 0.0)
    v = MissionDrone._ahead_velocity(d, 11.5)
    assert abs(v[1] - 6.5) < 1e-9


def test_a_neighbour_slowing_ahead_counts_with_its_velocity_one_reaction_ahead():
    import types
    from mission.agents.flight import MissionDrone
    rows = {}
    table = types.SimpleNamespace(get=lambda n: rows.get(n))
    d = types.SimpleNamespace(accel_ahead_s=1.0, cfg={"accel_mps2": 2.5}, table=table,
                              own_position=lambda: (0.0, 0.0, 45.0))

    def hear(t, vy, hold=None):
        rows["B"] = types.SimpleNamespace(sent_t=t, vx=0.0, vy=vy, vz=0.0, extra={"hold": hold})

    # B is 30 m ahead (north), flying away from us and braking at 3 m/s^2
    hear(10.0, 9.0)
    o = {"B": (0.0, 30.0, 45.0, 0.0, 9.0, 0.0)}
    MissionDrone._others_ahead(d, 10.0, o)
    assert o["B"][4] == 9.0                                      # one heartbeat: unchanged
    hear(10.5, 7.5)
    o = {"B": (0.0, 30.0, 45.0, 0.0, 7.5, 0.0)}
    MissionDrone._others_ahead(d, 10.5, o)
    assert abs(o["B"][4] - 4.5) < 1e-9                           # 7.5 - 3 x 1 s
    # speeding up away from us: never used (only the worse case counts)
    hear(11.0, 9.0)
    o = {"B": (0.0, 30.0, 45.0, 0.0, 9.0, 0.0)}
    MissionDrone._others_ahead(d, 11.0, o)
    assert o["B"][4] == 9.0
    # a holding neighbour already counts as stopped: left alone
    hear(11.5, 6.0, hold="X")
    o = {"B": (0.0, 30.0, 45.0, 0.0, 0.0, 0.0)}
    MissionDrone._others_ahead(d, 11.5, o)
    assert o["B"][3:] == (0.0, 0.0, 0.0)


def test_column_ops_book_the_whole_climb_and_the_whole_descent(planner):
    """Timing feedback (29 Nov; b015: 56 landers waited 52 s each for a take-off nearby): with
    timing.column_ops a take-off occupies its pad's neighbourhood for the whole climb + column_leave_s,
    and a landing from the start of its descent over the pad, as the run-time column check sees them."""
    sp = planner[0]
    sc = sp.sc
    keep = sc.column_ops
    try:
        sc.column_ops = True
        a, b = sp.takeoff_op(100.0)
        assert abs(a - (100.0 + sc.overhead)) < 1e-9
        assert abs(b - a - (sc.out_alt / sc.climb + sc.column_leave_s)) < 1e-9
        _ttr, tinfo = sp.tired_surveyor_track("T", 4, sp.t0 + 300.0, (-374.0, 15.0))
        assert sp.land_op_from(tinfo) == tinfo["down_t"]
        sc.column_ops = False
        assert sp.land_op_from(tinfo) == tinfo["low_t"]
    finally:
        sc.column_ops = keep


def test_rhythm_order_is_the_13_positions_by_first_deadline(planner):
    """D64 d: the fixed rhythm's order - every position once, by its formation drone's first deadline
    (with the mission's launch order: the Manager's sketch R0..R3, S1, S0, S3, S2, S4..S8)."""
    sp = planner[0]
    order = sp.rhythm_order()
    assert len(order) == 13 and len(set(order)) == 13
    dl = [sp.deadline(k, p, sp.takeoff[sp.roster[k][p]]) for k, p in order]
    assert dl == sorted(dl)


def _fake_rhythm(sp, monkeypatch, blocked, defer, empty):
    """The rhythm's own logic without the geometry: try_job is replaced by `blocked(p, H)` (True: this
    position cannot be handed over at H) and a commit that only notes the relief. Returns
    (the placed (position, H) list, problems)."""
    placed = []

    def try_job(p, H, tired, pool, *rest):
        if blocked(p, H):
            sp._why = "blocked (test)"
            return None
        return {"p": p, "H": H}

    def commit(ok, p, num, holder, t_off, *rest):
        placed.append((p, ok["H"]))
        holder[p] = f"fresh{num}"
        t_off[holder[p]] = 1e9               # (lasts to the end: this position is done)

    monkeypatch.setattr(sp, "try_job", try_job)
    monkeypatch.setattr(sp, "_commit", commit)
    monkeypatch.setattr(sp.sc, "rhythm_defer_max", defer)
    monkeypatch.setattr(sp.sc, "rhythm_empty_beats", empty)
    _jobs, problems = sp.schedule_rhythm(50.0, 400.0, {}, shifts=[0, 2, -2])
    return placed, problems


def test_rhythm_strict_stops_at_the_first_position_that_misses_its_beat(planner, monkeypatch):
    """D64 d as first built (the defaults rhythm_defer_max 0, rhythm_empty_beats 0): the order is
    fixed, so the first handover that cannot be placed ends the attempt."""
    sp = planner[0]
    order = sp.rhythm_order()
    placed, problems = _fake_rhythm(sp, monkeypatch, lambda p, H: p == order[2], 0, 0)
    assert [p for p, _ in placed] == order[:2]
    assert len(problems) == 1 and "no handover at slot 3" in problems[0] and "blocked (test)" in problems[0]


def test_rhythm_position_that_misses_its_beat_waits_and_goes_first_on_the_next(planner, monkeypatch):
    """T9-145 (rhythm_a: 643 of 765 attempts stopped at the 3rd or 5th handover, 300-500 s before the
    drone's deadline): with rhythm_defer_max 1 the blocked position waits, the beat goes to the next
    position in the order, and the waiting one is tried FIRST on the next beat. Every position is
    still relieved once, one per beat, no beat lost."""
    sp = planner[0]
    order = sp.rhythm_order()
    # the 3rd position cannot be handed over on the 3rd beat (500 s +- 2 s), only later
    placed, problems = _fake_rhythm(sp, monkeypatch, lambda p, H: p == order[2] and H < 540.0, 1, 0)
    assert problems == []
    assert [p for p, _ in placed] == order[:2] + [order[3], order[2]] + order[4:]
    assert [H for _, H in placed] == [400.0 + 50.0 * i for i in range(13)]
    assert sp.rhythm_stats == {"deferred": 1, "empty": 0}


def test_rhythm_only_as_many_positions_wait_as_allowed(planner, monkeypatch):
    """T9-145: with one waiting place, a second blocked position on the same beat ends the attempt
    (and names the position that found no place); with two it goes on."""
    sp = planner[0]
    order = sp.rhythm_order()

    def blocked(p, H):
        return p in (order[2], order[3]) and H < 540.0

    placed, problems = _fake_rhythm(sp, monkeypatch, blocked, 1, 0)
    assert len(placed) == 2 and len(problems) == 1 and f"{order[3][0]} {order[3][1]}" in problems[0]
    placed, problems = _fake_rhythm(sp, monkeypatch, blocked, 2, 0)
    assert problems == []
    # the 3rd beat goes to the 5th position; both waiting ones follow, most urgent deadline first
    assert [p for p, _ in placed][:5] == order[:2] + [order[4], order[2], order[3]]


def test_rhythm_empty_beat_when_nothing_fits_and_a_waiting_position_never_outlasts_its_deadline(planner, monkeypatch):
    """T9-145: with rhythm_empty_beats 1 a beat on which NOTHING can be placed stays empty and the
    rhythm goes on one beat later; two empty beats in a row end the attempt. A position that is
    never placed ends the attempt at its deadline at the latest (no plan may leave it flying)."""
    sp = planner[0]
    order = sp.rhythm_order()
    placed, problems = _fake_rhythm(sp, monkeypatch, lambda p, H: 495.0 < H < 505.0, 0, 1)
    assert problems == []
    assert [p for p, _ in placed] == order
    assert [H for _, H in placed] == [400.0, 450.0] + [550.0 + 50.0 * i for i in range(11)]
    assert sp.rhythm_stats == {"deferred": 0, "empty": 1}
    placed, problems = _fake_rhythm(sp, monkeypatch, lambda p, H: 495.0 < H < 555.0, 0, 1)
    assert len(placed) == 2 and len(problems) == 1
    # never placed: the others go on, the attempt ends once its deadline is behind the beat
    placed, problems = _fake_rhythm(sp, monkeypatch, lambda p, H: p == order[0], 1, 0)
    dl = sp.deadline(order[0][0], order[0][1], sp.takeoff[sp.roster[order[0][0]][order[0][1]]])
    assert len(problems) == 1 and "waited past its deadline" in problems[0]
    assert all(H <= dl + 50.0 + 2.0 for _, H in placed) and order[0] not in [p for p, _ in placed]


def test_t9_166_second_lock_on_point(world):
    """T9-166: an out-rider with lock_dx locks onto the scaled line that far east of the west
    zone's edge (two lane spares of one pass no longer chase the same point), then trails its
    lane as before; a lane west of that point ignores it; 0 is the old law exactly."""
    from mission.swap_plan import Job
    _cfg, _params, plan, sc, line = world
    x_goal = plan.lane_x[8]
    def ride(dx):
        r = Rider(sc, line, "out", 500.0, sc.exit_x, sc.exit_y, x_goal, sc.trail_m / sc.v, lock_dx=dx)
        lock_x = None
        for _ in range(20000):
            r.step(0.1)
            if r.locked and lock_x is None:
                lock_x = r.x
            if r.done:
                break
        return r, lock_x
    r0, x0 = ride(0.0)
    r30, x30 = ride(30.0)
    assert r0.done and r30.done
    assert x0 < sc.west_x + 10.0 and x30 > sc.west_x + 20.0      # the second point is ~30 m further east
    assert abs(r30.x - x_goal) < 1.0                            # and it still ends on its lane
    near = Rider(sc, line, "out", 500.0, sc.exit_x, sc.exit_y, plan.lane_x[0], 0.0, lock_dx=30.0)
    assert near.lock_dx == 0.0                                  # (lane 0 is west of the second point)
    assert Rider(sc, line, "out", 500.0, sc.exit_x, sc.exit_y, x_goal).lock_dx == 0.0
    assert Job(num=1, kind="surveyor", pos=8, spare="a", tired="b", pad_from=(0, 0), launch_t=0,
               handover_t=1).lock_dx_m == 0.0                   # (saved plans made before: 0)


def test_t9_181_a_vertical_move_does_not_hold_for_braking_room_past_its_own_end():
    """T9-181 (b028, 7 of 12 runs): a spare climbing to 45 m held 1 m short of it, 29.5 m from a
    lander hovering at 74 m over the next pad - the braking limit at the commanded 5 m/s is ~35 m,
    but the climb stops at 45 m, 29 m below the lander. The lander waited for the climber to leave;
    each waited for the other for 2,400 s. With the move's end known, a still drone that the rest
    of the move (plus our overshoot) never comes within R_SAFE + margin of is no hold."""
    from mission.safety import braking_conflict
    no_apron = lambda *a: False
    kw = dict(r_safe=20.0, accel_mps2=2.5, hold_margin_m=3.0, parked_min_m=6.0, airborne_above_m=1.0,
              in_apron_zone=no_apron, extra_m=2.0, reaction_s=1.0)
    me, v = (0.0, 0.0, 44.0), (0.0, 0.0, 5.0)
    lander = {"L": (6.0, 0.0, 74.0, 0.0, 0.0, 0.0)}
    assert braking_conflict(me, (0.0, 0.0, 0.0), v, lander, **kw) is not None          # (before: held)
    assert braking_conflict(me, (0.0, 0.0, 0.0), v, lander, leg_end=(0.0, 0.0, 45.0), **kw) is None
    # our overshoot counts: already at 5 m/s, the stop point is 5 m past 45 m (24.7 m from it)
    assert braking_conflict(me, v, v, lander, leg_end=(0.0, 0.0, 45.0), **kw) is None
    # ... but a drone the move really comes close to still holds us
    low = {"L": (0.0, 0.0, 66.0, 0.0, 0.0, 0.0)}
    assert braking_conflict(me, v, v, low, leg_end=(0.0, 0.0, 45.0), **kw) is not None
    # ... and so does a MOVING drone (its motion is not a fixed point)
    moving = {"L": (6.0, 0.0, 74.0, 0.0, 0.0, -2.0)}
    assert braking_conflict(me, v, v, moving, leg_end=(0.0, 0.0, 45.0), **kw) is not None
