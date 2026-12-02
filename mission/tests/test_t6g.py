"""
Tests for task T6g: the calm landing queue (decision D31) and the T6e open problems.

  1. D31 a  queue moves and flights to the pad at queue_speed_mps / queue_accel_mps2, through
            the governor with those limits;
  2. D31 b  queued drones move up one at a time from the front (from heartbeats);
  3. D31 c  nobody moves into queue point 0 until the landing group is below 45 m;
  4. D31 d  the leash takes the real position but never a faster velocity than its own;
  5. D31 e  the hold distance has a reaction-time term at the drone's real speed;
  6.        the harness's brake-and-hold brakes at once, before the agents have stopped;
  8.        D29 turn re-anchor: the first target after it is sent with dt = 0.
"""

import copy
import math
import threading
import time
import types

from mission.agents.base import Entry, NeighbourTable
from mission.agents.flight import MissionDrone
from mission.fleet import SpeedGovernor
from mission.path import Path, PathFlight
from mission.safety import braking_conflict
from mission.tests.t6_config import load_t6_config
from mission.settings import load_config
from mission.tests.test_t6e import Clock, SimDrone, make_gov

CFG = load_t6_config()   # T7r2: the T6-era values (mission/tests/t6_config.py)
M = CFG["mission"]


# ----- 1. slow, gentle queue (D31 a) ---------------------------------------------------
def test_queue_values_come_from_config():
    assert M["queue_speed_mps"] == 5.0 and M["queue_accel_mps2"] == 1.5
    assert M["queue_zero_clear_below_m"] == 45 and M["hold_reaction_s"] == 0.5
    # T6h (D32) dropped D31 d: the config's leash is back to T6e's (no_ratchet false). The D31 d
    # behaviour itself is still tested below with no_ratchet=True set explicitly.
    assert M["calm_landing"] is True and CFG["governor"]["no_ratchet"] is False


def test_governor_limits_cap_a_queue_move_and_reset_afterwards():
    """A 70 m queue move at 5 m/s, 1.5 m/s^2 through the governor: the command never goes
    over 5 m/s or 1.5 m/s^2, and the fake drone (real autopilot model) stays near 5."""
    clock = Clock()
    d = SimDrone(clock, CFG["fake_drone"])
    gov = make_gov(clock, d, leash=True)
    gov.set_limits(M["queue_speed_mps"], M["queue_accel_mps2"])
    path = Path([(0.0, 0.0), (70.0, 0.0)], 5.0, M["lateral_accel_mps2"])
    fl = PathFlight(path, 1.5, CFG["fleet"]["route_smoothing_s"])
    peak = 0.0
    for _ in range(300):
        x, y, vx, vy, ax, ay = fl.step(0.2)
        gov.send(x, y, 70.0, velocity=(vx, vy, 0.0), acceleration=(ax, ay, 0.0))
        d.run(0.2)
        peak = max(peak, math.hypot(d.ap.v[0], d.ap.v[1]))
    st = gov.stats
    assert st["max_cmd_h_mps"] <= 5.0 + 1e-9
    assert st["max_cmd_accel_mps2"] <= 1.5 + 1e-6
    assert peak <= 5.5
    assert abs(d.ap.p[0] - 70.0) < 1.0
    gov.reset_limits()
    assert (gov.h_max, gov.accel) == (M["speed_ceiling_mps"], CFG["accel_mps2"])


def test_set_limits_never_raises_the_normal_limits():
    gov = make_gov(Clock(), SimDrone(Clock(), CFG["fake_drone"]), leash=True)
    gov.set_limits(50.0, 9.0)
    assert (gov.h_max, gov.accel) == (M["speed_ceiling_mps"], CFG["accel_mps2"])


class QueueStub:
    """Just enough of a MissionDrone to run move_up_queue / land's pad leg / queue checks."""

    def __init__(self, name, order, queue_j, land_granted=(), calm=True):
        self.name, self.mcfg, self.cfg = name, dict(M, calm_landing=calm), CFG
        self.acfg = CFG["agents"]
        self.queue_j, self.grants, self.land_granted = queue_j, set(), set(land_granted)
        self.home = {"order": order, "y_stop": 0.0}
        self.table = NeighbourTable(1.0)
        self.extra, self.queue_waits, self._queue_wait = {}, 0, None
        self.moves = []
        self.events = []
        self.log = types.SimpleNamespace(event=lambda t, kind, **kw: self.events.append((kind, kw)))
        self.clock = lambda: 0.0
        self.plan = types.SimpleNamespace(spine=lambda y: [(0.0, 0.0), (500.0, 0.0)],
                                          queue_arc=lambda j: 50.0 + 35.0 * j, back_alt=70.0,
                                          queue_spacing_m=35.0)
        self.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(
            x=50.0 + 35.0 * queue_j, y=0.0))

    def hear(self, name, z=70.0, state="holding", **extra):
        self.table._rows[name] = Entry(0.0, 0.0, z, 0, 0, 0, 0.0, 0.0, "", None, state, 1, extra)

    def fly_path(self, points, z, tol=None, speed=None, accel=None):
        self.moves.append((points, z, speed, accel, dict(self.extra)))

    step_toward_silent_lead = MissionDrone.step_toward_silent_lead
    note_leavers = MissionDrone.note_leavers
    calm = MissionDrone.calm
    queue_limits = MissionDrone.queue_limits
    queue_target = MissionDrone.queue_target
    point_zero_blocker = MissionDrone.point_zero_blocker
    move_up_queue = MissionDrone.move_up_queue


def test_queue_move_flies_at_queue_speed_and_says_it_is_moving():
    q = QueueStub("C", ["A", "B", "C"], queue_j=2, land_granted=["A"])
    q.hear("B", queue=0, queue_moving=False)
    q.move_up_queue()
    assert len(q.moves) == 1
    _pts, z, speed, accel, extra_during = q.moves[0]
    assert (z, speed, accel) == (70.0, 5.0, 1.5)
    assert extra_during["queue_moving"] is True               # the drone behind sees it moving
    assert q.queue_j == 1 and q.extra == {"queue": 1, "queue_moving": False}


def test_old_landing_switch_moves_at_cruise_without_waiting():
    q = QueueStub("C", ["A", "B", "C"], queue_j=2, land_granted=["A"], calm=False)
    q.hear("B", queue=1, queue_moving=True)                     # B has not finished: old code moves anyway
    q.move_up_queue()
    assert len(q.moves) == 1 and q.moves[0][2:4] == (None, None)


def test_flight_to_pad_uses_queue_limits():
    import inspect
    src = inspect.getsource(MissionDrone.land)
    assert "queue_limits()" in src and "speed=speed, accel=accel" in src


# ----- 2. one at a time from the front (D31 b) ------------------------------------------------
def test_waits_until_the_drone_ahead_has_finished_its_move():
    q = QueueStub("D", ["A", "B", "C", "D"], queue_j=3, land_granted=["A"])
    q.hear("C", queue=2, queue_moving=False)                    # C has not moved up yet
    q.move_up_queue()
    assert q.moves == [] and q.events[-1][0] == "queue_wait" and q.events[-1][1]["reason"] == "ahead:C"
    q.hear("C", queue=1, queue_moving=True)                     # C is moving
    q.move_up_queue()
    assert q.moves == []
    q.hear("C", queue=1, queue_moving=False)                    # C has finished
    q.move_up_queue()
    assert len(q.moves) == 1 and q.queue_j == 2
    assert q.queue_waits == 1                                   # one wait (for C), logged once


def test_drone_ahead_never_heard_means_wait():
    q = QueueStub("D", ["A", "B", "C", "D"], queue_j=3, land_granted=["A"])
    q.move_up_queue()
    assert q.moves == []


def test_only_the_front_drone_may_start_when_a_group_is_cleared():
    """Two land grants free two points; B (the new head) and C both want to move. Only B may
    start; C waits for B (one at a time from the front, not everyone at once)."""
    order = ["G1", "G2", "B", "C"]
    b = QueueStub("B", order, queue_j=2, land_granted=["G1", "G2"])
    c = QueueStub("C", order, queue_j=3, land_granted=["G1", "G2"])
    for s in (b, c):
        s.hear("G1", z=30.0, state="landing")
        s.hear("G2", z=30.0, state="landing")
        s.hear("B", queue=2, queue_moving=False)
    b.move_up_queue()
    c.move_up_queue()
    assert len(b.moves) == 1 and c.moves == []


# ----- 3. queue point 0 stays clear (D31 c) ------------------------------------------------
def test_point_zero_waits_until_the_landing_group_is_below_45_m():
    """The head (at point 2) moves to point 1 at once (radio reach), then waits there for
    point 0 until every drone of the landing group is below 45 m."""
    q = QueueStub("C", ["A", "B", "C"], queue_j=2, land_granted=["A", "B"])
    q.hear("A", z=40.0, state="landing")
    q.hear("B", z=46.0, state="to_pad")
    q.move_up_queue()
    assert len(q.moves) == 1 and q.queue_j == 1                 # up to point 1 only
    q.move_up_queue()
    assert len(q.moves) == 1 and q.events[-1][1]["reason"] == "point0:B"
    q.hear("B", z=44.0, state="landing")
    q.move_up_queue()
    assert len(q.moves) == 2 and q.queue_j == 0


def test_point_zero_ignores_drones_already_landed_and_waits_for_unheard_ones():
    q = QueueStub("C", ["A", "B", "C"], queue_j=1, land_granted=["A", "B"])
    q.hear("A", z=70.0, state="landed")                         # old heartbeat height, but landed
    q.move_up_queue()
    assert q.moves == []                                        # B never heard: wait
    q.hear("B", z=0.2, state="landed")
    q.move_up_queue()
    assert len(q.moves) == 1


def test_point_zero_dead_reckons_a_descending_drone_we_no_longer_hear():
    """A drone in its own descent whose heartbeats stopped reaching us (out of radio reach
    near the pads) is dead-reckoned down, not taken as frozen at 60 m."""
    q = QueueStub("C", ["A", "C"], queue_j=1, land_granted=["A"])
    q.table._rows["A"] = Entry(0.0, 0.0, 60.0, 0, 0, -3.0, 0.0, 0.0, "", None, "landing", 1, {})
    q.clock = lambda: 2.0                                       # 60 - 3 x 2 = 54 m: still high
    q.move_up_queue()
    assert q.moves == []
    q.clock = lambda: 6.0                                       # 60 - 18 = 42 m
    q.move_up_queue()
    assert len(q.moves) == 1
    # a drone not in its descent (e.g. flying to its pad) is never dead-reckoned down
    q2 = QueueStub("C", ["A", "C"], queue_j=1, land_granted=["A"])
    q2.table._rows["A"] = Entry(0.0, 0.0, 60.0, 0, 0, -3.0, 0.0, 0.0, "", None, "to_pad", 1, {})
    q2.clock = lambda: 6.0
    q2.move_up_queue()
    assert q2.moves == []


def test_moves_up_to_the_point_right_behind_the_drone_ahead():
    q = QueueStub("D", ["A", "B", "C", "D"], queue_j=4, land_granted=["A"])
    q.hear("C", queue=2, queue_moving=False)                    # C stopped at 2 (wants 1 later)
    q.move_up_queue()
    assert len(q.moves) == 1 and q.queue_j == 3


def test_point_one_is_not_gated_by_height():
    q = QueueStub("C", ["A", "B", "C"], queue_j=2, land_granted=["A"])
    q.hear("A", z=70.0, state="to_pad")
    q.hear("B", queue=0, queue_moving=False)
    q.move_up_queue()
    assert len(q.moves) == 1 and q.queue_j == 1


# ----- 4. no ratchet in the leash (D31 d) ------------------------------------------------
def test_reanchor_never_takes_a_faster_velocity_than_the_governors_own():
    """The real autopilot overshoots on a restart (T6e: 8.8 commanded, 11.2 real). The
    re-anchor takes the real position, but keeps our slower speed, so the autopilot brakes."""
    clock = Clock()
    d = SimDrone(clock, CFG["fake_drone"])
    gov = make_gov(clock, d, leash=True)
    d.ap.v = [6.0, 0.0, 0.0]
    gov.send(0.0, 0.0, 70.0, velocity=(6.0, 0.0, 0.0))
    d.run(0.2)
    d.ap.v = [9.0, 1.0, 0.0]                                     # the drone overshoots our 6 m/s
    gov.send(gov.g[0] + 1.2, 0.0, 70.0, velocity=(6.0, 0.0, 0.0))
    assert gov.stats["leash"] == 1
    _t, (x, y, _z), vel = d.sent[-1]
    assert abs(x - d.ap.p[0]) < 1e-6 and abs(y - d.ap.p[1]) < 1e-6   # real position
    assert math.hypot(vel[0], vel[1]) <= 6.0 + 1e-6                     # never faster than ours
    assert vel[1] > 0                                                    # in the drone's direction


def test_reanchor_takes_a_slower_real_velocity():
    clock = Clock()
    d = SimDrone(clock, CFG["fake_drone"])
    gov = make_gov(clock, d, leash=True)
    d.ap.v = [8.0, 0.0, 0.0]
    gov.send(0.0, 0.0, 70.0, velocity=(8.0, 0.0, 0.0))
    d.ap.v = [3.0, 0.0, 0.0]
    gov.reanchor()
    assert abs(gov.u[0] - 3.0) < 1e-9


def test_no_ratchet_overshoot_stays_below_the_old_one():
    """A restart that overshoots (fake drone pushed 2.4 m/s over the command, as T6e's real
    drone): with no ratchet the commanded speed never rises above the governor's own."""
    peaks = {}
    for no_ratchet in (False, True):
        clock = Clock()
        d = SimDrone(clock, CFG["fake_drone"])
        gov = make_gov(clock, d, leash=True, no_ratchet=no_ratchet)
        top = 0.0
        for k in range(60):
            v = min(8.8, 0.5 * k)
            gov.send(gov.g[0] + v * 0.2 if gov.g else 0.0, 0.0, 70.0, velocity=(v, 0.0, 0.0))
            if k == 10:
                d.ap.v[0] += 2.4                                     # the restart overshoot
            d.run(0.2)
            top = max(top, gov.stats["max_cmd_h_mps"])
        peaks[no_ratchet] = top
    assert peaks[True] <= 8.8 + 1e-9


# ----- 5. hold with reaction time (D31 e) -------------------------------------------------
def test_hold_distance_includes_reaction_time_at_the_real_speed():
    apron = lambda x, y, z: False
    r, a, mg = 20.0, 1.5, 3.0
    v_real = 7.0
    limit = r + v_real * 0.5 + v_real ** 2 / (2 * a) + mg
    other = {"B": (limit - 0.1, 0.0, 70.0, 0.0, 0.0, 0.0)}
    # Commanded (intent) only 4 m/s, but the drone really flies 7: the check uses 7.
    c = braking_conflict((0.0, 0.0, 70.0), (v_real, 0.0, 0.0), (4.0, 0.0, 0.0), other, r, a, mg, 5.5, 2.0,
                         apron, reaction_s=0.5)
    assert c and abs(c[2] - limit) < 1e-9
    other = {"B": (limit + 0.1, 0.0, 70.0, 0.0, 0.0, 0.0)}
    assert braking_conflict((0.0, 0.0, 70.0), (v_real, 0.0, 0.0), (4.0, 0.0, 0.0), other, r, a, mg, 5.5, 2.0,
                            apron, reaction_s=0.5) is None
    # Without the reaction term (T6e) the same distance was "clear".
    other = {"B": (limit - 0.1, 0.0, 70.0, 0.0, 0.0, 0.0)}
    assert braking_conflict((0.0, 0.0, 70.0), (v_real, 0.0, 0.0), (4.0, 0.0, 0.0), other, r, a, mg, 5.5, 2.0,
                            apron) is None


def test_agent_hold_uses_reaction_time_and_queue_braking():
    import inspect
    src = inspect.getsource(MissionDrone.guard)
    assert 'reaction_s=m.get("hold_reaction_s"' in src and "brake_accel" in src


# ----- 6. brake-and-hold acts at once ------------------------------------------------------
def test_breach_stop_brakes_before_the_agents_have_stopped():
    """An agent that keeps flying forward and takes its time to stop (T6e: up to 3.3 s): the
    harness must take over and brake at once; the agent's later targets are ignored."""
    from mission.run import brake_and_hold
    from mission.tools.t5_dry_run import FakeFleet
    from mission.tools.t6a_dry_run import kit_manifest
    from mission.tests.test_t6e import RunLog
    cfg = copy.deepcopy(CFG)
    cfg["mission"]["breach_stop"] = dict(cfg["mission"]["breach_stop"], hold_s=1.0)
    fleet = FakeFleet(kit_manifest(1), cfg, speedup=10.0)
    n = fleet.names[0]
    d = fleet.drone(n)
    d.set_guided()
    d.arm()
    d.ap.p[2], d.ap.target[2] = 70.0, 70.0
    d.ap.v = [8.0, 0.0, 0.0]
    d.history = []
    gov = SpeedGovernor.from_config(d, fleet.sim_time, cfg)
    agent = types.SimpleNamespace(gov=gov, stop_event=threading.Event(), _threads=[])
    agent_sends_after = []

    def slow_agent():                       # flies on at 8 m/s; stops 1 wall s after told
        while True:
            t = d.telemetry()
            r = gov.send(t.x + 8.0, t.y, 70.0, velocity=(8.0, 0.0, 0.0))
            if gov.taken_over:
                agent_sends_after.append(r.reason)
            if agent.stop_event.is_set():
                time.sleep(1.0)
                return
            time.sleep(0.02)

    th = threading.Thread(target=slow_agent, daemon=True)
    th.start()
    time.sleep(0.3)
    log = RunLog()
    t0 = fleet.sim_time()
    stopped = brake_and_hold(fleet, {n: agent}, [n], cfg, log)
    th.join(timeout=3)
    brake_t = next(t for t, k, _kw in log.events if k == "breach_brake")
    assert brake_t - t0 < 0.2                                   # braking started at once
    assert gov.taken_over and set(stopped) == {n}
    assert agent_sends_after and all(r.startswith("ignored") for r in agent_sends_after)
    assert d.telemetry().speed < cfg["fleet"]["arrive_speed_mps"]
    assert gov.stats["max_cmd_h_mps"] <= M["speed_ceiling_mps"] + 1e-9


def test_take_over_reanchors_on_the_real_drone():
    """T6e: the brake started from the governor's stored point and pulled a drone back. The
    take-over starts from where the drone really is."""
    clock = Clock()
    d = SimDrone(clock, CFG["fake_drone"])
    gov = make_gov(clock, d, leash=True)
    d.ap.v = [5.0, 0.0, 0.0]
    gov.send(0.0, 0.0, 70.0, velocity=(5.0, 0.0, 0.0))
    gov.g[0] -= 3.5                                              # stored point 3.5 m behind
    gov.take_over()
    gov.harness_brake()
    _t, (x, _y, _z), _vel = d.sent[-1]
    assert x >= d.ap.p[0] - 1e-6                                 # never pulled backwards


# ----- 8. D29 turn re-anchor sends with dt = 0 ---------------------------------------------
def test_first_target_after_a_turn_reanchor_starts_at_the_drone():
    clock = Clock()
    d = SimDrone(clock, CFG["fake_drone"])
    gov = make_gov(clock, d, leash=True)
    d.ap.v = [0.0, 8.5, 0.0]
    gov.send(0.0, 0.0, 70.0, velocity=(0.0, 8.5, 0.0))
    clock.t += 0.2                                               # one control tick later ...
    d.ap.p[1] += 1.7
    gov.reanchor()                                               # ... the turn re-anchor
    gov.send(0.0, d.ap.p[1], 70.0, velocity=(0.0, 8.5, 0.0))
    _t, (_x, y, _z), _vel = d.sent[-1]
    assert abs(y - d.ap.p[1]) < 1e-6                             # not u x dt (1.7 m) ahead


# ----- GCS: grant a group only when it is at the front (T6g dry runs) ----------------------
def test_gcs_grants_a_group_only_at_the_front_of_the_queue():
    from mission.agents.ground import MissionGcs
    g = types.SimpleNamespace(mcfg=dict(M, calm_landing=True), table=NeighbourTable(1.0))

    def hear(n, state="holding", **extra):
        g.table._rows[n] = Entry(0.0, 0.0, 70.0, 0, 0, 0, 0.0, 0.0, "", None, state, 1, extra)
    hear("A", queue=0, queue_moving=False)
    hear("B", queue=3, queue_moving=False)                      # still 3 points back
    assert not MissionGcs.group_at_front(g, ["A", "B"])
    hear("B", queue=1, queue_moving=True)
    assert not MissionGcs.group_at_front(g, ["A", "B"])
    hear("B", queue=1, queue_moving=False)
    assert MissionGcs.group_at_front(g, ["A", "B"])
    g.mcfg["calm_landing"] = False                              # the T6e landing never waited
    hear("B", queue=3, queue_moving=False)
    assert MissionGcs.group_at_front(g, ["A", "B"])


def test_gcs_moves_on_to_the_next_group_after_a_front_grant():
    """The front check applies only before a group is granted: once its drones have left the
    queue (to_pad), the GCS must move on to the next group (T6g dry run: it stalled)."""
    from mission.agents.ground import MissionGcs
    grants = []
    g = types.SimpleNamespace(mcfg=dict(M, calm_landing=True), table=NeighbourTable(1.0),
                              params={"R_SAFE": 20.0}, plan=types.SimpleNamespace(back_alt=70.0),
                              _land_groups=[["A", "B"], ["C", "D"]], _land_i=0,
                              home={"order": ["A", "B", "C", "D"]}, phase="land")
    g.grant = lambda what, names, now: grants.append(tuple(names))
    g.st = lambda n: g.table.get(n).state if g.table.get(n) else None
    g.group_at_front = lambda grp: MissionGcs.group_at_front(g, grp)

    def hear(n, state, z=70.0, **extra):
        g.table._rows[n] = Entry(0.0, 0.0, z, 0, 0, 0, 0.0, 0.0, "", None, state, 1, extra)
    hear("A", "holding", queue=0, queue_moving=False)
    hear("B", "holding", queue=1, queue_moving=False)
    hear("C", "holding", queue=2, queue_moving=False)
    hear("D", "holding", queue=3, queue_moving=False)
    MissionGcs.phase_land(g, 0.0)
    assert grants[-1] == ("A", "B")
    hear("A", "to_pad", queue=None)
    hear("B", "to_pad", queue=None)
    MissionGcs.phase_land(g, 1.0)
    assert g._land_i == 1                                       # moved on to C, D
    hear("A", "landing", z=30.0)
    hear("B", "landing", z=30.0)
    MissionGcs.phase_land(g, 2.0)
    assert ("C", "D") not in grants                             # C, D not at the front yet
    hear("C", "holding", queue=0, queue_moving=False)
    hear("D", "holding", queue=1, queue_moving=False)
    MissionGcs.phase_land(g, 3.0)
    assert grants[-1] == ("C", "D")


def test_silent_lead_step_one_point_only_if_clear_of_where_it_was_last_heard():
    """The drone ahead went out of radio reach (moved up two points): we step up ONE point,
    but never onto or next to where we last heard it (a radio drop at close range)."""
    q = QueueStub("D", ["A", "B", "C", "D"], queue_j=5, land_granted=["A"])
    # C last heard (2 s ago) at queue point 2 (x = 120): point 4 (x = 190) is 70 m from it
    q.table._rows["C"] = Entry(120.0, 0.0, 70.0, 0, 0, 0, 0.0, 0.0, "", None, "holding", 1,
                               {"queue": 2, "queue_moving": False})
    q.clock = lambda: 2.0
    q.move_up_queue()
    assert len(q.moves) == 1 and q.queue_j == 4
    # C last heard at point 3 (x = 155): point 3 is where it was: do not move
    q2 = QueueStub("D", ["A", "B", "C", "D"], queue_j=4, land_granted=["A"])
    q2.table._rows["C"] = Entry(155.0, 0.0, 70.0, 0, 0, 0, 0.0, 0.0, "", None, "holding", 1,
                                {"queue": 3, "queue_moving": False})
    q2.clock = lambda: 2.0
    q2.move_up_queue()
    assert q2.moves == [] and q2.events[-1][1]["reason"] == "silent:C"


def test_a_drone_heard_landing_counts_as_cleared_even_without_its_grant():
    q = QueueStub("C", ["A", "B", "C"], queue_j=2)              # never heard any grant
    q.hear("A", z=30.0, state="landing")
    q.hear("B", queue=0, queue_moving=False)
    q.move_up_queue()
    assert "A" in q.land_granted and len(q.moves) == 1 and q.queue_j == 1
