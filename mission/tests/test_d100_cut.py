"""
Decision 100 (T7r2 lab round 4, two relays killed, 24 Nov): the second relay was lost at
504 s; the D50 pull-in (new turn rows +-168.64 m) applied only from the NEXT pass. The pass
in progress still ran south to the old row (-229.14 m), which the two relays left cannot reach
(hop 125 m, R_COMM 100); the end-of-sweep recall then stopped the line exactly there, the
west surveyor stayed 152 m from the nearest relay, the GCS heard no surveyor again and waited
for ever.

Now the GCS cuts the pass IN PROGRESS at the new row when the line flies the same for the
next turns_cut_lead_s (every agent applies TURNS_GO before anything changes); otherwise the
old rule (from the next pass) stays.
"""

import types

from mission.agents.sortie_gcs import SortieGcs
from mission.sweep import LineSchedule
from mission.tests.test_t7r2_agents import CFG, PLAN, gcs_stub

Y_NEW = 168.64
LEAD = CFG["mission"]["turns_cut_lead_s"]


def sched():
    return LineSchedule(PLAN.x_near, PLAN.y_turn, *PLAN.route_args)


def rel_at_y(s, seg, y):
    """First time (sweep-relative) in segment seg at which the line passes y."""
    t, end = s.starts[seg], s.starts[seg + 1]
    sign = 1.0 if s.segments[seg].end[1] > s.segments[seg].start[1] else -1.0
    while t < end:
        if sign * (s.ref(t)[1] - y) >= 0:
            return t
        t += 0.05
    return end


def test_cut_keeps_the_line_the_same_until_it_brakes_and_never_passes_the_new_row():
    old, new = sched(), sched()
    assert old.segments[1].end[1] < -PLAN.y_turn + 1e-6          # pass 1 runs south to the old row
    t_go = rel_at_y(old, 1, -40.0)                                # round 4: the line near y = -40
    assert new.cut_keeps_ref(1, Y_NEW, t_go + LEAD)
    new.set_turn_y(1, Y_NEW, cut=True)
    t = old.starts[1]
    while t <= t_go + LEAD:                                       # nothing changes before the lead
        assert abs(old.ref(t)[1] - new.ref(t)[1]) < 0.01, t
        t += 0.1
    t = 0.0
    while t < new.duration:                                       # from the cut on: inside +-Y_NEW
        y = new.ref(t)[1]
        if t >= new.starts[1] and t >= rel_at_y(old, 1, -Y_NEW + 1.0):
            assert abs(y) <= Y_NEW + 1e-6, (t, y)
        t += 0.25
    assert abs(new.segments[1].end[1] + Y_NEW) < 1e-9 and new.segments[1].start == old.segments[1].start
    assert all(abs(seg.end[1]) == Y_NEW for seg in new.segments[1:])


def test_no_cut_once_the_line_is_close_to_the_new_row():
    s = sched()
    t_late = rel_at_y(s, 1, -Y_NEW + 20.0)                        # 20 m before the new row: braking
    assert not s.cut_keeps_ref(1, Y_NEW, t_late + LEAD)
    t_past = rel_at_y(s, 1, -Y_NEW - 5.0)                         # already past it
    assert not s.cut_keeps_ref(1, Y_NEW, t_past)


def gcs_for_pull_in(now_rel):
    g = gcs_stub()
    g.sched, g.t0, g.k = sched(), 1000.0, 1
    g.turns, g.turns_num = None, 0
    g.alive = lambda names: list(names)
    g.formation = list(PLAN.roles)
    g.table = types.SimpleNamespace(get=lambda n: types.SimpleNamespace(extra={"turns": 1}))
    return g, 1000.0 + now_rel


def test_gcs_cuts_the_pass_in_progress():
    g, now = gcs_for_pull_in(rel_at_y(sched(), 1, -40.0))
    SortieGcs.pull_in(g, now, PLAN.n_relays - 2)
    go = g.turns["go"]
    assert go["cut"] is True and go["from_seg"] == 1
    y = g.turns["y"]
    assert abs(g.sched.segments[1].end[1] + y) < 1e-9             # the recall stops inside the new rows
    assert any(p.get("cmd") == "TURNS_GO" and p.get("cut") for p in g.sent)


def test_gcs_keeps_the_next_pass_rule_when_too_late_to_cut():
    s = sched()
    y = None
    g, now = gcs_for_pull_in(rel_at_y(s, 1, -PLAN.y_turn + 3.0))
    SortieGcs.pull_in(g, now, PLAN.n_relays - 2)
    go = g.turns["go"]
    y = g.turns["y"]
    assert go["cut"] is False and go["from_seg"] >= 2
    assert abs(abs(g.sched.segments[1].end[1]) - PLAN.y_turn) < 1e-9 and y < PLAN.y_turn
