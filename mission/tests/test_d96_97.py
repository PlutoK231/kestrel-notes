"""
T7r2 lab round 3, two relays killed (23 Nov):

  Decision 96: with two relays lost and a spare on its pad that could NOT launch (too little
  sweep left), the GCS returned before the D50 pull-in; the line kept its full width with 2
  relays and a hop reached 112.8 m. The pull-in now follows the relays on the chain.
  Decision 97: a drone giving way first steps sideways out of the other's column (a surveyor
  giving way waited at 45 m 19.8 m beside the drone it gave way to, which then climbed back to
  45 m right beside it: 19.98 m).
"""

import math
import types

from mission.agents.base import Entry, NeighbourTable
from mission.agents.flight import MissionDrone
from mission.agents.sortie_gcs import SortieGcs
from mission.tests.test_t7r2_agents import CFG, PLAN, RELAYS, gcs_stub

R_SAFE = 20.0


# ----- decision 96 -------------------------------------------------------------------------
def test_two_relays_lost_pull_in_runs_although_a_spare_waits_on_its_pad():
    g = gcs_stub()
    spare = PLAN.spares[0]
    g.lost = {RELAYS[1]: 480.0, RELAYS[2]: 502.0}
    g.replaced, g.spares = {}, [spare]
    g.st = lambda n: "ready"
    g.sweep_end_t = lambda: 524.0                       # 20 s left: under replace_min_s
    g.gcs_free = lambda: True
    pulled = []
    g.pull_in = lambda now, live: pulled.append(live)
    g.grant = lambda *a, **k: (_ for _ in ()).throw(AssertionError("no launch with 20 s left"))
    SortieGcs.manage_relays(g, 504.0)
    assert pulled == [PLAN.n_relays - 2]


def test_one_relay_lost_no_pull_in_and_the_spare_launches_when_there_is_time():
    g = gcs_stub()
    spare = PLAN.spares[0]
    g.lost, g.replaced, g.spares = {RELAYS[1]: 480.0}, {}, [spare]
    g.st = lambda n: "ready"
    g.sweep_end_t = lambda: 480.0 + CFG["mission"]["replace_min_s"] + 10.0
    g.gcs_free = lambda: True
    pulled, grants = [], []
    g.pull_in = lambda now, live: pulled.append(live)
    g.grant = lambda what, to, now, replace=None: grants.append((what, to))
    g.replace_info = lambda key, dead: {}
    SortieGcs.manage_relays(g, 481.0)
    assert pulled == [] and grants == [("launch", [spare])]


# ----- decision 97 -------------------------------------------------------------------------
def give_way_stub(other_xy, me_xy=(-284.3, -11.2), z=45.0):
    events, legs = [], []
    s = types.SimpleNamespace(name="S11", mcfg=CFG["mission"], params={"R_SAFE": R_SAFE}, give_ways=0,
                              state="to_pad", table=NeighbourTable(1.0), clock=lambda: 810.0)
    s.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(x=me_xy[0], y=me_xy[1], z=z))
    s.log = types.SimpleNamespace(event=lambda t, kind, **k: events.append((kind, k)))
    s.plan = types.SimpleNamespace(fence=PLAN.fence)
    s.fly_leg = lambda x, y, zz, *a, **k: legs.append((x, y, zz))
    s.table._rows["S5"] = Entry(other_xy[0], other_xy[1], 32.0, 0, 0, 0, 810.0, 810.0, "", None, "climbing", 1, {})
    return s, events, legs


def test_giving_way_inside_the_others_column_steps_sideways_first():
    s, events, legs = give_way_stub((-303.9, -8.2))      # 19.8 m sideways (round 3)
    MissionDrone.give_way_side_step(s, "S5")
    assert len(legs) == 1
    x, y, z = legs[0]
    assert z == 45.0
    assert math.hypot(x + 303.9, y + 8.2) >= CFG["mission"]["give_way_side_m"]
    assert PLAN.fence.contains(x, y, 45.0)
    assert events and events[0][0] == "give_way_side_step"


def test_giving_way_already_clear_sideways_does_not_move():
    s, events, legs = give_way_stub((-330.0, -8.2))      # 45.7 m sideways
    MissionDrone.give_way_side_step(s, "S5")
    assert legs == [] and events == []


# ----- decision 98 -------------------------------------------------------------------------
def surveyor_pair_stub(name, other_name, me, other_xy, t):
    from mission.agents.sortie import SortieSurveyor
    from mission.tests.test_t7r2_agents import PARAMS, Clock, hear
    s = SortieSurveyor.__new__(SortieSurveyor)
    s.name, s.plan, s.mcfg, s.cfg, s.params, s.fcfg = name, PLAN, CFG["mission"], CFG, PARAMS, CFG["fleet"]
    s.table, s.lost, s.replaced = NeighbourTable(1.0), set(), {}
    s.clock = Clock()
    s.clock.t = t
    s.extra, s._hold, s.holds, s.state = {}, None, 0, "outbound"
    s.events = []
    s.log = types.SimpleNamespace(event=lambda t, kind, **k: s.events.append(kind))
    s.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(
        x=me[0], y=me[1], z=45.0, vx=0.0, vy=0.0, vz=0.0, speed=0.0))
    s.own_position = lambda: (me[0], me[1], 45.0)
    s.own_velocity = lambda: (0.0, 0.0, 0.0)
    hear(s.table, other_name, "outbound", t - 0.05, role="surveyor", x=other_xy[0], y=other_xy[1], z=45.0)
    return s


def test_a_mutual_hold_is_broken_by_the_later_name_yielding():
    """Decision 98 (lab round 3, BER 1e-4): a launch pair at y = +12.4 and -12.4 m (24.8 m),
    both still closing sideways toward their tracks, held for each other for ever."""
    A, B = "lab_iris_gimbal_nocam_1", "lab_iris_gimbal_nocam_7"   # A < B: B yields
    a = surveyor_pair_stub(A, B, (-368.0, 12.4), (-368.0, -12.4), 1600.0)
    b = surveyor_pair_stub(B, A, (-368.0, -12.4), (-368.0, 12.4), 1600.0)
    ia, ib = (0.0, -1.0, 0.0), (0.0, 1.0, 0.0)                    # each closing toward its track
    a.own_velocity, b.own_velocity = (lambda: (0.0, -1.1, 0.0)), (lambda: (0.0, 1.1, 0.0))
    a.table.get(B).vy, b.table.get(A).vy = 1.1, -1.1               # both moving at 1.1 m/s (round 3)
    assert a.guard(ia) and b.guard(ib)                            # both hold (limit 25.1 m)
    a.own_velocity = b.own_velocity = lambda: (0.0, 0.0, 0.0)     # now both at rest
    a.table.get(B).vy = b.table.get(A).vy = 0.0
    for t in (1603.0, 1606.0):                                    # each hears the other holding for it
        for s, o, i in ((a, b, ia), (b, a, ib)):
            s.clock.t = t
            s.table.get(o.name).extra.update(o.extra)
            s.table.get(o.name).sent_t = s.table.get(o.name).recv_t = t - 0.05
            s.guard(i)
    assert b.extra.get("yield_to") == A and "mutual_hold_yield" in b.events
    assert a.extra.get("yield_to") is None
    # A now sees B yielding to it: R_SAFE + yield margin, so A moves on; B keeps holding.
    a.clock.t = b.clock.t = 1607.0
    a.table.get(B).extra.update(b.extra)
    a.table.get(B).sent_t = a.table.get(B).recv_t = 1606.95
    assert a.guard(ia) is False or a._hold is None or a.clock.t - a._hold[1] < CFG["mission"]["min_hold_s"]
    a.clock.t = 1608.0
    a.table.get(B).sent_t = a.table.get(B).recv_t = 1607.95
    assert a.guard(ia) is False
    assert b.guard(ib) is True
    # When the hold ends (A has left), B's yield ends with it.
    b.table._rows[A].y = 40.0
    b.clock.t = 1610.0
    b.table.get(A).sent_t = b.table.get(A).recv_t = 1609.95
    assert b.guard(ib) is False and b.extra.get("yield_to") is None


def test_a_one_sided_hold_never_yields():
    A, B = "lab_iris_gimbal_nocam_1", "lab_iris_gimbal_nocam_7"
    b = surveyor_pair_stub(B, A, (-368.0, -12.4), (-368.0, 12.4), 1600.0)
    b.own_velocity = lambda: (0.0, 1.1, 0.0)
    b.table.get(A).vy = -1.1
    assert b.guard((0.0, 1.0, 0.0))
    b.own_velocity = lambda: (0.0, 0.0, 0.0)
    b.table.get(A).vy = 0.0
    b.clock.t = 1610.0
    b.table.get(A).sent_t = b.table.get(A).recv_t = 1609.95          # A is NOT holding for us
    b.guard((0.0, 1.0, 0.0))
    assert b.extra.get("yield_to") is None


# ----- decision 99 -------------------------------------------------------------------------
def test_following_slows_early_enough_for_the_lab_autopilots_lag():
    """Decision 99 (lab rounds 3-4): surveyor 13 coming home along the chain path toward surveyor
    5, which waits at its gate on 13's route. At 833 s (gap 36.9 m) the cap with
    follow_reaction_s 1.2 was 5.0 m/s and the drone, braking 1-2 s late, came 19.77 m close.
    With the configured reaction time the cap there is clearly lower, and 6 m further on
    (one second at the old speed) it is near walking pace."""
    from mission.path import Path, follow_speed_cap
    m = CFG["mission"]
    path = Path([(-260.0, 10.0), (-326.0, 5.0)], 8.5, m["lateral_accel_mps2"])
    five = {"S5": (-326.0, 6.8, 45.0, 0.0, 0.0, 0.0)}

    def cap(x, reaction):
        me = (x, 10.0 - (x + 260.0) / -66.0 * 5.0, 45.0)
        s_me, _ = path.project(me[:2])
        return follow_speed_cap(path, s_me, me, five, R_SAFE, CFG["accel_mps2"], m["follow_margin_m"], reaction,
                                min(m["follow_lateral_m"], R_SAFE), m["follow_vertical_m"], 2.0)
    assert m["follow_reaction_s"] >= 2.0
    assert cap(-289.3, m["follow_reaction_s"]) < cap(-289.3, 1.2) - 0.8
    assert cap(-295.3, m["follow_reaction_s"]) < 2.5
