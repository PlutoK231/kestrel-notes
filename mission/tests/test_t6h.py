"""
Tests for task T6h: trickle recall from the far end (decision D32).

  2. GO HOME one drone at a time from the far east end, relays last; the next one only
     recall_gap_s after the previous left AND not while a drone with a pad closer than
     recall_pad_sep_m is descending (GCS, from heartbeats);
  3. the trip home: climb to 45 m where it is, straight to above its own pad with a gentle
     start, descent at 5 m/s (1.5 m/s^2) that slows down in time, then LAND;
  5. the leash is back to T6e's (the re-anchor copies the drone's real velocity);
  6. gentle starts: legs from rest outside the sweep speed up at most 1.5 m/s^2, braking
     stays at accel_mps2;
  7. speed loop off (fixed cruise 8.5 m/s);
  8. the planner's trickle model.
"""

import copy
import math
import threading
import types

from mission.agents.base import Entry, NeighbourTable
from mission.agents.flight import MissionDrone
from mission.agents.ground import MissionGcs
from mission.fleet import Result, SpeedGovernor
from mission.path import Path, PathFlight
from mission.tests.t6_config import load_t6_config
from mission.settings import load_config
from mission.tests.test_t6e import Clock, SimDrone, make_gov

CFG = load_t6_config()   # T7r2: the T6-era values (mission/tests/t6_config.py)
M = CFG["mission"]


def test_t6h_values_come_from_config():
    # D33 (after T6h's first round): pad rule off, home along the line and the relay chain
    assert M["recall_mode"] == "trickle" and M["recall_route"] == "spine"
    assert M["recall_gap_s"] == 25 and M["recall_alt_m"] == 45 and M["recall_pad_sep_m"] == 0
    assert M["recall_descent_mps"] == 5.0 and M["recall_descent_accel_mps2"] == 1.5
    assert M["start_accel_mps2"] == 1.5
    assert M["speed_loop"] is False and CFG["speed_mps"] == 8.5
    assert CFG["governor"]["no_ratchet"] is False


# ----- 2. the GCS: one at a time from the far end ---------------------------------------
def gcs_stub(spine_order, pads, **mcfg):
    """Just enough of a MissionGcs for the trickle phase."""
    g = types.SimpleNamespace(mcfg=dict(M, **mcfg), table=NeighbourTable(1.0), name="GCS",
                              params={"R_SAFE": 20.0},
                              plan=types.SimpleNamespace(spine_order=spine_order, pads=pads),
                              phase="recall", events=[], grants=[])
    g.log = types.SimpleNamespace(event=lambda t, kind, **k: g.events.append((t, kind, k)))
    g.grant = lambda what, names, now: g.grants.append((now, what, tuple(names)))
    g.st = lambda n: g.table.get(n).state if g.table.get(n) else None
    for f in ("trickle_mode", "begin_trickle", "trickle_block", "phase_land_trickle", "phase_land"):
        setattr(g, f, types.MethodType(getattr(MissionGcs, f), g))
    return g


def hear(g, n, state, z=20.0, x=None, y=0.0):
    """Put drone n in the GCS's table. By default every drone sits 100 m from the next one
    along the spine (D34 a: far enough apart sideways); x, y place it explicitly."""
    if x is None:
        x = 100.0 * g.plan.spine_order.index(n) if n in g.plan.spine_order else 0.0
    g.table._rows[n] = Entry(x, y, z, 0, 0, 0, 0.0, 0.0, "", None, state, 1, {})


# spine order = relays nearest the GCS first, then surveyors west to east
SPINE = ["R1", "R2", "S0", "S1", "S2"]
FAR_PADS = {"R1": (0.0, 0.0), "R2": (30.0, 0.0), "S0": (60.0, 0.0), "S1": (90.0, 0.0), "S2": (120.0, 0.0)}


def test_order_is_far_east_first_relays_last():
    g = gcs_stub(SPINE, FAR_PADS)
    g.begin_trickle(SPINE, 0.0)
    assert g._trickle == ["S2", "S1", "S0", "R2", "R1"] and g.phase == "land"


def test_next_go_home_waits_for_the_gap_after_the_previous_left():
    g = gcs_stub(SPINE, FAR_PADS)
    for n in SPINE:
        hear(g, n, "waiting_home")
    g.begin_trickle(SPINE, 0.0)
    g.phase_land(0.0)
    assert g.grants[-1] == (0.0, "home", ("S2",))
    g.phase_land(5.0)                                   # S2 not heard leaving: S1 waits
    assert all(gr[2] != ("S1",) for gr in g.grants)
    hear(g, "S2", "climbing")
    g.phase_land(6.0)                                   # S2 left at 6.0
    g.phase_land(30.9)
    assert all(gr[2] != ("S1",) for gr in g.grants)     # 24.9 s: not yet
    g.phase_land(31.0)
    assert g.grants[-1] == (31.0, "home", ("S1",))      # 25 s after it left


def test_go_home_is_repeated_until_the_drone_is_heard_leaving():
    g = gcs_stub(SPINE, FAR_PADS)
    for n in SPINE:
        hear(g, n, "waiting_home")
    g.begin_trickle(SPINE, 0.0)
    g.phase_land(0.0)
    g.phase_land(1.0)
    assert [gr for gr in g.grants if gr[2] == ("S2",)][-1][0] == 1.0


def test_no_go_home_while_a_drone_with_a_nearby_pad_is_descending():
    """The D32 pad rule (recall_pad_sep_m 24; off by default since D33) still works if set."""
    pads = dict(FAR_PADS, S1=(126.0, 0.0))             # S1's pad 6 m from S2's
    g = gcs_stub(SPINE, pads, recall_pad_sep_m=24)
    for n in SPINE:
        hear(g, n, "waiting_home")
    g.begin_trickle(SPINE, 0.0)
    g.phase_land(0.0)
    hear(g, "S2", "landing", z=30.0)                    # S2 already descending onto its pad
    g.phase_land(1.0)
    g.phase_land(40.0)
    assert all(gr[2] != ("S1",) for gr in g.grants)
    assert g.trickle_block("S1", 40.0) == "pad:S2"
    hear(g, "S2", "landed", z=0.2)
    g.phase_land(41.0)
    assert g.grants[-1] == (41.0, "home", ("S1",))


def test_a_far_pad_does_not_wait_for_a_descent():
    g = gcs_stub(SPINE, FAR_PADS)                       # pads 30 m apart
    for n in SPINE:
        hear(g, n, "waiting_home")
    g.begin_trickle(SPINE, 0.0)
    g.phase_land(0.0)
    hear(g, "S2", "landing", z=30.0)
    g.phase_land(1.0)
    g.phase_land(26.0)
    assert g.grants[-1] == (26.0, "home", ("S1",))


def test_done_once_every_drone_has_landed():
    g = gcs_stub(SPINE, FAR_PADS)
    for n in SPINE:
        hear(g, n, "landed", z=0.2)
    g.begin_trickle(SPINE, 0.0)
    g._sent_t = {n: 0.0 for n in SPINE}
    g._left_t = {n: 0.0 for n in SPINE}
    g._trickle_i = len(SPINE)
    g.phase_land(1.0)
    assert g.phase == "done"


def test_queue_mode_still_uses_the_queue_landing():
    """recall_mode queue: phase_land without a trickle order is the T6g queue code."""
    g = gcs_stub(SPINE, FAR_PADS, recall_mode="queue")
    assert not g.trickle_mode()
    assert getattr(g, "_trickle", None) is None


# ----- 3. the trip home ---------------------------------------------------------------
class TripStub:
    """A MissionDrone with every move recorded instead of flown."""

    def __init__(self):
        self.calls = []
        self.name, self.mcfg, self.fcfg, self.cfg = "D", M, CFG["fleet"], CFG
        self.grants = {"home"}
        self.plan = types.SimpleNamespace(pads={"D": (-356.0, 3.0)}, land_from_m=M["land_from_m"],
                                          roles={"D": ("surveyor", 3)}, x_near=-200.0)
        self.drone = types.SimpleNamespace(set_mode=lambda m: self.calls.append(("mode", m)) or Result(True),
                                           wait_disarmed=lambda: Result(True),
                                           telemetry=lambda: types.SimpleNamespace(x=100.0, y=-229.0, z=20.0))
        self.log = types.SimpleNamespace(event=lambda *a, **k: None)
        self.clock = lambda: 0.0
        self.wait_for = lambda cond, what: None
        self.set_state = lambda s, **k: self.calls.append(("state", s))
        self.vertical = lambda z, v, tol=0.5, accel=None: self.calls.append(("vertical", z, v, accel))
        self.fly_path = lambda pts, z, tol=None, speed=None, accel=None, start_accel=None: \
            self.calls.append(("path", pts, z, start_accel))
        self.step = lambda r: r


def test_trip_home_climbs_to_45_flies_straight_to_its_pad_and_descends_at_5():
    s = TripStub()
    MissionDrone.trickle_home(s)
    assert s.calls == [
        ("state", "climbing"), ("vertical", 45, M["climb_mps"], None),
        ("state", "to_pad"), ("path", [(-200.0, -229.0), (-356.0, 3.0)], 45, 1.5),   # D33: line, chain
        ("state", "landing"), ("vertical", M["land_from_m"], 5.0, 1.5),
        ("mode", "LAND"), ("state", "landed")]


def test_spine_route_option_goes_along_the_line_first():
    from mission.agents.flight import trickle_route
    plan = TripStub().plan
    assert trickle_route(plan, "D", (100.0, -229.0), "straight") == [(-356.0, 3.0)]
    assert trickle_route(plan, "D", (100.0, -229.0), "spine") == [(-200.0, -229.0), (-356.0, 3.0)]
    plan.roles["D"] = ("relay", 1)                      # relays are on the chain already
    assert trickle_route(plan, "D", (-300.0, -50.0), "spine") == [(-356.0, 3.0)]


def vertical_stub(z0):
    """A MissionDrone whose vertical() really flies the fake autopilot through the governor."""
    clock = Clock()
    d = SimDrone(clock, CFG["fake_drone"])
    d.ap.p = [0.0, 0.0, z0]
    d.motion = types.SimpleNamespace(rate_hz=5)
    s = types.SimpleNamespace(cfg=CFG, mcfg=M, fcfg=CFG["fleet"], drone=d, clock=clock,
                              stop_event=threading.Event(), brake_accel=CFG["accel_mps2"])
    s.gov = SpeedGovernor.from_config(d, clock, CFG)
    s.poll = lambda: None
    s.guard = lambda v: False
    s.step = lambda r: r
    log = []

    def tick(rate):
        d.run(1.0 / rate)                               # advances the clock too
        log.append((d.ap.p[2], d.ap.v[2], s.gov.velocity()[2]))
        if clock.t > 120:
            s.stop_event.set()
    s._sleep_tick = tick
    s.settled = types.MethodType(MissionDrone.settled, s)
    s._vertical = types.MethodType(MissionDrone._vertical, s)
    return s, log


def test_descent_at_5_mps_slows_down_in_time_and_stops_at_3_m():
    """Without a planned slow-down the governor would brake only at 3 m: from 5 m/s at
    1.5 m/s^2 that is 8.3 m further down (below the ground)."""
    s, log = vertical_stub(45.0)
    MissionDrone.vertical(s, 3.0, 5.0, accel=1.5)
    assert not s.stop_event.is_set()                    # it finished
    assert min(z for z, _v, _c in log) >= 2.5           # never more than 0.5 m below 3 m
    assert min(c for _z, _v, c in log) >= -5.0 - 1e-9   # commanded never faster than 5 m/s
    assert min(v for _z, v, _c in log) <= -4.5          # it really reached about 5 m/s
    assert (s.gov.v_max, s.gov.v_accel) == (CFG["governor"]["vertical_max_mps"],
                                            CFG["governor"]["vertical_accel_mps2"])   # limits reset
    assert s.brake_accel == CFG["accel_mps2"]


# ----- 5. leash back to T6e's ------------------------------------------------------------
def test_leash_reanchor_copies_the_real_velocity_again():
    clock = Clock()
    d = SimDrone(clock, CFG["fake_drone"])
    gov = SpeedGovernor.from_config(d, clock, CFG)
    assert gov.no_ratchet is False
    d.ap.v = [6.0, 0.0, 0.0]
    gov.send(0.0, 0.0, 70.0, velocity=(6.0, 0.0, 0.0))
    d.run(0.2)
    d.ap.v = [8.0, 0.0, 0.0]                              # faster than our 6 m/s
    gov.reanchor()
    assert abs(gov.u[0] - 8.0) < 1e-9                     # copied (T6e), not capped at 6 (D31 d)


# ----- 6. gentle starts --------------------------------------------------------------------
def test_gentle_start_speeds_up_at_1_5_and_still_brakes_at_2_5():
    path = Path([(0.0, 0.0), (400.0, 0.0)], 8.5, M["lateral_accel_mps2"])
    fl = PathFlight(path, CFG["accel_mps2"], CFG["fleet"]["route_smoothing_s"], start_accel_mps2=1.5)
    acc = []
    for _ in range(40):
        fl.step(0.1)
        acc.append(fl.acc)
    assert max(acc) <= 1.5 + 1e-6 and fl.w <= 1.5 * 4.0 + 1e-6   # at most 6 m/s after 4 s
    for _ in range(10):
        fl.step(0.1, hold=True)
        acc.append(fl.acc)
    assert min(acc) <= -CFG["accel_mps2"] + 1e-9             # a hold brakes at 2.5


def test_gentle_start_leg_through_the_governor_commands_at_most_1_5():
    clock = Clock()
    d = SimDrone(clock, CFG["fake_drone"])
    gov = make_gov(clock, d, leash=True, no_ratchet=False)
    gov.set_start_accel(M["start_accel_mps2"])            # as fly_path(start_accel=...) does
    path = Path([(0.0, 0.0), (300.0, 0.0)], 8.5, M["lateral_accel_mps2"])
    fl = PathFlight(path, CFG["accel_mps2"], CFG["fleet"]["route_smoothing_s"], start_accel_mps2=1.5)
    peak = 0.0
    for k in range(40):                                   # the first 8 s: speeding up
        # like fly_path: the first route step has dt = 0 (as the governor's first send)
        x, y, vx, vy, ax, ay = fl.step(0.2 if k else 0.0)
        gov.send(x, y, 70.0, velocity=(vx, vy, 0.0), acceleration=(ax, ay, 0.0))
        d.run(0.2)
        peak = max(peak, math.hypot(d.ap.v[0], d.ap.v[1]))
    assert gov.stats["max_cmd_accel_mps2"] <= 1.5 + 0.05
    assert peak <= 8.8


def test_launch_legs_use_the_gentle_start():
    """The three launch legs pass start_accel_mps2 (MissionDrone.run, from the code)."""
    import inspect
    src = inspect.getsource(MissionDrone.run)
    assert src.count("start_accel=ga") == 3 and 'mcfg.get("start_accel_mps2")' in src


# ----- 7. speed loop off -------------------------------------------------------------------
def test_speed_loop_off_makes_no_decision():
    g = types.SimpleNamespace(mcfg=dict(M), t0=0.0, sched=None, _speed_decided=set(), speed_history=[])
    MissionGcs.speed_loop(g, 500.0)                       # would crash on sched=None if it ran
    assert g.speed_history == []


# ----- 8. the planner's trickle model --------------------------------------------------------
def planner():
    from mission.mission_plan import fleet_size, plan_mission_t6 as plan_mission
    from mission.settings import load_params
    from mission.tools.t6a_dry_run import kit_manifest
    params = load_params(CFG["params_file"])

    def plan(**over):
        c = copy.deepcopy(CFG)
        c["mission"].update(over)
        ns, nr, _l, _g = fleet_size(c, params, kit_manifest(24))
        return plan_mission(c, params, kit_manifest(ns + nr))
    return plan


def test_planner_keeps_every_trickle_sortie_within_the_cap():
    p = planner()()
    e = p.info["expected"]
    assert max(e["sortie_s"].values()) <= p.info["sortie_cap_s"] + 1e-6


def test_planner_lands_far_east_first_relays_last_at_least_a_gap_apart():
    p = planner()(recall_pad_sep_m=0)
    land = p.info["expected"]["landing"]
    order = list(reversed(p.spine_order))
    times = [land[n] for n in order]
    assert order[-1] == p.name_of("relay", 0) and order[0] == p.name_of("surveyor", max(p.lane_x))
    # the trips get shorter westward, so landings are a little less than a gap apart
    assert all(b - a > 10.0 for a, b in zip(times, times[1:]))


def test_pad_rule_costs_sweep_time_in_the_planner():
    """The numbers in the T6h report (Problem 1): with the kit's pads (12 in a 30 x 6 m
    block) the pad rule nearly serialises the landings."""
    with_rule = planner()(recall_pad_sep_m=24)             # D32's rule (dropped by D33)
    without = planner()()
    sweep = lambda p: p.info["sweep_end_after_first_takeoff_s"] - p.info["expected"]["start_t"]
    assert sweep(without) > sweep(with_rule) + 100.0


def test_governor_start_accel_limits_speeding_up_only():
    clock = Clock()
    d = SimDrone(clock, CFG["fake_drone"])
    gov = make_gov(clock, d, leash=False, no_ratchet=False)
    gov.set_start_accel(1.5)
    gov.send(0.0, 0.0, 70.0, velocity=(0.0, 0.0, 0.0))
    clock.t += 0.2
    gov.send(10.0, 0.0, 70.0, velocity=(8.0, 0.0, 0.0))        # asks for a big speed-up
    assert gov.u[0] <= 1.5 * 0.2 + 1e-9
    gov.u = [8.0, 0.0, 0.0]
    clock.t += 0.2
    gov.brake()                                                  # braking keeps 2.5 m/s^2
    assert abs(gov.u[0] - (8.0 - CFG["accel_mps2"] * 0.2)) < 1e-6
    gov.reset_limits()
    assert gov.accel_up is None


def test_d33_default_never_waits_for_a_nearby_pad():
    pads = dict(FAR_PADS, S1=(126.0, 0.0))             # S1's pad 6 m from S2's
    g = gcs_stub(SPINE, pads)
    for n in SPINE:
        hear(g, n, "waiting_home")
    g.begin_trickle(SPINE, 0.0)
    g.phase_land(0.0)
    hear(g, "S2", "landing", z=30.0)
    g.phase_land(1.0)
    g.phase_land(26.0)
    assert g.grants[-1] == (26.0, "home", ("S1",))     # only the 25 s gap


# ===== T6h round 3 (D34): no deadlocks on the trip home ====================================
def test_d34_values_come_from_config():
    assert M["recall_clear_rsafe"] == 2.0          # x R_SAFE (20 m) = 40 m
    assert M["give_way_after_s"] == 3.0
    assert CFG["fake_drone"]["stall"] is None      # the fake stall is for dry runs only


def test_d34a_next_go_home_waits_until_the_previous_is_40_m_away_sideways():
    g = gcs_stub(SPINE, FAR_PADS)
    for n in SPINE:
        hear(g, n, "waiting_home")
    hear(g, "S1", "waiting_home", x=-166.0, y=-229.0)
    g.begin_trickle(SPINE, 0.0)
    g.phase_land(0.0)                                   # S2 goes
    hear(g, "S2", "climbing", z=30.0, x=-110.0, y=-229.0)
    g.phase_land(1.0)                                   # S2 left at 1.0
    hear(g, "S2", "to_pad", z=45.0, x=-130.0, y=-229.0) # delayed: still 36 m from S1's column
    g.phase_land(40.0)                                  # 39 s > 25 s, but too close
    assert all(gr[2] != ("S1",) for gr in g.grants)
    assert g._trickle_wait == "near:S2"
    hear(g, "S2", "to_pad", z=45.0, x=-206.0, y=-229.0) # 40 m past S1 (and 25 m above it)
    g.phase_land(41.0)
    assert g.grants[-1] == (41.0, "home", ("S1",))


def test_d34a_a_landed_previous_drone_is_always_clear():
    g = gcs_stub(SPINE, FAR_PADS)
    for n in SPINE:
        hear(g, n, "waiting_home", x=0.0)               # everyone in one spot (worst case)
    g.begin_trickle(SPINE, 0.0)
    g.phase_land(0.0)
    hear(g, "S2", "climbing", x=0.0)
    g.phase_land(1.0)
    g.phase_land(30.0)
    assert all(gr[2] != ("S1",) for gr in g.grants)     # 0 m away: waits
    hear(g, "S2", "landed", z=0.2, x=0.0)
    g.phase_land(31.0)
    assert g.grants[-1] == (31.0, "home", ("S1",))


def test_d34a_off_with_zero():
    g = gcs_stub(SPINE, FAR_PADS, recall_clear_rsafe=0)
    for n in SPINE:
        hear(g, n, "waiting_home", x=0.0)
    g.begin_trickle(SPINE, 0.0)
    g.phase_land(0.0)
    hear(g, "S2", "climbing", x=0.0)
    g.phase_land(1.0)
    g.phase_land(26.0)
    assert g.grants[-1] == (26.0, "home", ("S1",))      # the D32/D33 rule only


class GiveWayStub:
    """Just enough of a MissionDrone for check_give_way()."""

    def __init__(self, name, state="climbing", **mcfg):
        self.name, self.state, self.mcfg = name, state, dict(M, **mcfg)
        self.plan = types.SimpleNamespace(spine_order=SPINE)
        self.table = NeighbourTable(1.0)
        self.extra = {}
        self.trickle_rank = types.MethodType(MissionDrone.trickle_rank, self)

    def holds_for(self, other, since):
        self._hold = [other, since]
        self.extra["hold"] = other

    def other_holds(self, other, for_whom):
        self.table._rows[other] = Entry(0, 0, 45, 0, 0, 0, 0.0, 0.0, "", None, "to_pad", 1,
                                        {"hold": for_whom})


def give_way_raised(s, now):
    try:
        MissionDrone.check_give_way(s, now)
    except Exception as e:                              # GiveWay
        return e
    return None


def test_d34b_the_drone_sent_later_gives_way_after_3_s_of_a_mutual_hold():
    # trickle order = spine reversed: S2 first, then S1. S1 (sent later) climbs under S2.
    s = GiveWayStub("S1")
    s.holds_for("S2", since=10.0)
    s.other_holds("S2", for_whom="S1")
    assert give_way_raised(s, 13.0) is None             # 3.0 s: not yet ("more than 3 s")
    g = give_way_raised(s, 13.1)
    assert g is not None and g.other == "S2" and abs(g.held_s - 3.1) < 1e-9
    assert s._hold is None and s.extra["hold"] is None  # we stop holding: we go down instead


def test_d34b_the_drone_sent_first_keeps_going():
    s = GiveWayStub("S2", state="to_pad")
    s.holds_for("S1", since=10.0)
    s.other_holds("S1", for_whom="S2")
    assert give_way_raised(s, 30.0) is None
    assert s._hold[0] == "S1"                           # it keeps its normal hold until clear


def test_d34b_no_give_way_unless_the_other_holds_for_us_too():
    s = GiveWayStub("S1")
    s.holds_for("S2", since=10.0)
    s.other_holds("S2", for_whom=None)                  # S2 is moving: just a normal hold
    assert give_way_raised(s, 30.0) is None
    s.other_holds("S2", for_whom="R2")                  # S2 holds for someone else
    assert give_way_raised(s, 30.0) is None


def test_d34b_only_on_the_trip_home_and_can_be_switched_off():
    s = GiveWayStub("S1", state="sweeping")
    s.holds_for("S2", since=10.0)
    s.other_holds("S2", for_whom="S1")
    assert give_way_raised(s, 30.0) is None
    s = GiveWayStub("S1", give_way_after_s=None)
    s.holds_for("S2", since=10.0)
    s.other_holds("S2", for_whom="S1")
    assert give_way_raised(s, 30.0) is None


def test_d34b_guard_puts_whom_we_hold_for_in_the_heartbeat():
    from mission.tests.test_t6c import GuardStub
    clock = types.SimpleNamespace(t=0.0)
    s = GuardStub(lambda: clock.t)
    s.other = (23.0, 0.0, 70.0)                         # 23 m ahead: a hold (as in test_t6c)
    assert MissionDrone.guard(s, (1.0, 0.0, 0.0))
    assert s.extra["hold"] == s._hold[0]
    s.other = (60.0, 0.0, 70.0)
    clock.t = 2.0
    assert not MissionDrone.guard(s, (1.0, 0.0, 0.0))
    assert s.extra["hold"] is None


def test_d34b_trip_home_gives_way_then_starts_again_from_the_climb():
    from mission.agents.flight import GiveWay
    s = TripStub()
    real_vertical = s.vertical
    raised = []

    def vertical(z, v, tol=0.5, accel=None):
        real_vertical(z, v, tol, accel)
        if z == 45 and not raised:                      # the first climb meets a mutual hold
            raised.append(1)
            raise GiveWay("X", 3.2)

    s.vertical = vertical
    s.give_way = lambda other, held, wait_z: s.calls.append(("give_way", other, held, wait_z))
    MissionDrone.trickle_home(s)
    assert s.calls[:4] == [("state", "climbing"), ("vertical", 45, M["climb_mps"], None),
                           ("give_way", "X", 3.2, 20.0), ("state", "climbing")]
    assert ("state", "to_pad") in s.calls and s.calls[-1] == ("state", "landed")


def test_d34b_give_way_goes_back_down_and_waits_until_40_m_clear():
    events, calls = [], []
    pos = {"z": 32.0}
    s = types.SimpleNamespace(name="S1", mcfg=M, params={"R_SAFE": 20.0}, give_ways=0, state="climbing",
                              table=NeighbourTable(1.0), clock=lambda: 50.0)
    s.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(x=-166.0, y=-229.0, z=pos["z"]))
    s.log = types.SimpleNamespace(event=lambda t, kind, **k: events.append((kind, k)))
    s.set_state = lambda st, **k: calls.append(("state", st))
    s.vertical = lambda z, v, tol=0.5, accel=None: calls.append(("vertical", z, v))
    seen = []

    def wait_for(cond, what):
        s.table._rows["S2"] = Entry(-153.8, -229.0, 45, 0, 0, 0, 0, 0, "", None, "to_pad", 1, {})
        seen.append(cond())                              # 12 m away: not clear
        s.table._rows["S2"] = Entry(-205.0, -229.0, 45, 0, 0, 0, 0, 0, "", None, "to_pad", 1, {})
        seen.append(cond())                              # 39 m: not clear
        s.table._rows["S2"] = Entry(-206.5, -229.0, 45, 0, 0, 0, 0, 0, "", None, "to_pad", 1, {})
        seen.append(cond())                              # 40.5 m: clear
    s.wait_for = wait_for
    MissionDrone.give_way(s, "S2", 3.2, 20.0)
    assert calls == [("state", "giving_way"), ("vertical", 20.0, M["climb_mps"])]
    assert seen == [False, False, True]
    assert [e[0] for e in events] == ["give_way", "give_way_end"] and s.give_ways == 1
    assert events[0][1]["other"] == "S2" and events[0][1]["to_z"] == 20.0


def test_fake_stall_ignores_targets_for_5_s_once():
    from mission.fleet import Motion, VehicleInfo
    from mission.tools.t5_dry_run import FakeDrone
    t = {"now": 0.0}
    clock = lambda: t["now"]
    clock.speedup = 1.0
    info = VehicleInfo("A", 1, "", (0.0, 0.0, 0.0), 0.0, None)
    dcfg = dict(CFG["fake_drone"], command_delay_s=0.0, telemetry_delay_s=0.0,
                stall={"drone": "A", "after_s": 100.0, "above_m": 21.0, "seconds": 5.0})
    d = FakeDrone(info, clock, Motion.from_config(CFG), CFG["fleet"], dcfg)
    d.arm()
    d.send_target(0, 0, 20.0, 0)
    t["now"] = 30.0
    d.send_target(0, 0, 45.0, 0)                        # before after_s: a normal climb
    t["now"] = 60.0
    assert abs(d.telemetry().z - 45.0) < 0.5
    d.send_target(0, 0, 20.0, 0)
    t["now"] = 110.0
    assert abs(d.telemetry().z - 20.0) < 0.5
    d.send_target(0, 0, 45.0, 0)                        # stall starts: hovers 5 s
    t["now"] = 114.9
    d.send_target(0, 0, 45.0, 0)
    assert abs(d.telemetry().z - 20.0) < 0.5
    t["now"] = 115.1
    d.send_target(0, 0, 45.0, 0)                        # stall over: climbs
    t["now"] = 140.0
    assert abs(d.telemetry().z - 45.0) < 0.5
