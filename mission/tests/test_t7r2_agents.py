"""
T7r2 agent rules without a simulator: which relays a relay counts (D50: act on 1 s of
silence; LOST never counts; before START the relays still flying out count), its D50 place,
the pad gate (D51), and the GCS's loss confirmation.
"""

import math
import types

import pytest

from mission.agents.base import Entry, NeighbourTable
from mission.agents.sortie import SortieMixin, SortieRelay
from mission.agents.sortie_gcs import SortieGcs
from mission.mission_plan import plan_mission
from mission.settings import load_config, load_params
from mission.sweep import LineSchedule
from mission.tools.t6a_dry_run import kit_manifest

CFG = load_config()
PARAMS = load_params(CFG["params_file"])
PLAN = plan_mission(CFG, PARAMS, kit_manifest(14), t_start=100.0)
RELAYS = {k: PLAN.name_of("relay", k) for k in range(4)}


class Clock:
    t = 1000.0

    def __call__(self):
        return self.t


def hear(table, name, state, t, role="relay", slot=0, x=0.0, y=0.0, z=20.0, pad=None, sortie=1):
    table._rows[name] = Entry(x, y, z, 0, 0, 0, t, t, role, slot, state, 1, {"pad": pad, "sortie": sortie})


def relay(k, t0=990.0):
    r = SortieRelay.__new__(SortieRelay)
    r.name, r.plan, r.mcfg, r.params, r.cfg = RELAYS[k], PLAN, CFG["mission"], PARAMS, CFG
    r.index, r.role, r.k = k, "relay", 1
    r.clock = Clock()
    r.table = NeighbourTable(1.0)
    r.lost, r.replaced = set(), {}
    r.relay_names = dict(RELAYS)
    r.t0, r.stop_after = t0, None
    r.near_route = LineSchedule(PLAN.x_near, PLAN.y_turn, *PLAN.route_args)
    return r


def test_relay_counts_working_neighbours_and_drops_a_silent_one_after_1s():
    r = relay(2)
    for k in (0, 1, 3):
        hear(r.table, RELAYS[k], "on_station", 999.8, slot=k)
    assert r.counted_relays(1000.0) == [0, 1, 2, 3]
    hear(r.table, RELAYS[1], "on_station", 998.75, slot=1)         # 1.05 s silent while others heard
    assert r.counted_relays(1000.0) == [0, 2, 3]
    (x, y, z), _v, rank, n = r.relay_target(1000.0)
    assert (rank, n) == (1, 3)                                     # re-spaced for 3 at once


def test_a_stall_of_our_own_reception_suspects_nobody():
    r = relay(2)
    for k in (0, 1, 3):
        hear(r.table, RELAYS[k], "on_station", 998.5, slot=k)      # everyone 1.5 s quiet
    assert r.counted_relays(1000.0) == [0, 1, 2, 3]


def test_lost_and_silent_relay_never_counts_and_going_home_does_not_count():
    r = relay(0)
    for k in (1, 2, 3):
        hear(r.table, RELAYS[k], "on_station", 999.9, slot=k)
    r.lost.add(RELAYS[3])
    hear(r.table, RELAYS[3], "on_station", 997.5, slot=3)          # LOST and silent 2.5 s
    hear(r.table, RELAYS[2], "climbing", 999.9, slot=2)
    assert r.counted_relays(1000.0) == [0, 1]
    assert RELAYS[3] not in r.others(1000.0)                       # a crashed drone is no obstacle


def test_a_lost_relay_that_is_heard_still_counts_and_is_avoided():
    """T7r2: the GCS can confirm a drone lost while the chain is split; a drone we still hear
    stays counted and stays an obstacle."""
    r = relay(0)
    for k in (1, 2, 3):
        hear(r.table, RELAYS[k], "on_station", 999.9, slot=k)
    r.lost.add(RELAYS[3])
    assert r.counted_relays(1000.0) == [0, 1, 2, 3]
    assert RELAYS[3] in r.others(1000.0)


def test_before_start_relays_still_flying_out_count():
    r = relay(0, t0=None)
    hear(r.table, RELAYS[1], "outbound", 999.9, slot=1)
    hear(r.table, RELAYS[2], "ground", 999.9, slot=2)
    assert r.counted_relays(1000.0) == [0, 1, 2, 3]                # 3 not heard yet: still expected
    r.lost.add(RELAYS[3])
    assert r.counted_relays(1000.0) == [0, 1, 2]


def test_joining_replacement_counts():
    r = relay(0)
    for k in (1, 2):
        hear(r.table, RELAYS[k], "on_station", 999.9, slot=k)
    r.lost.add(RELAYS[3])
    r.relay_names[3] = "spare"
    hear(r.table, "spare", "outbound", 999.9, slot=3, z=45.0)
    assert r.counted_relays(1000.0) == [0, 1, 2]                    # not yet: still flying out
    hear(r.table, "spare", "joining", 999.95, slot=3, z=45.0)
    assert r.counted_relays(1000.0) == [0, 1, 2, 3]


def test_relay_place_and_feed_forward_follow_the_schedule():
    r = relay(3)
    for k in (0, 1, 2):
        hear(r.table, RELAYS[k], "on_station", 999.95, slot=k)
    (x, y, z), (vx, vy), rank, n = r.relay_target(1000.0)
    assert (rank, n) == (3, 4) and z == CFG["survey_alt_m"]
    ex, ey = r.line_end(1000.0)
    # the 4 s moving average of the exact place: within a few metres of it
    assert math.dist((x, y, z), PLAN.relay_geo.point((ex, ey), 3, 4)) < 3.0
    assert math.hypot(vx, vy) < CFG["speed_mps"]                     # a fraction of the line's speed


def drone_for_gate(name, pad):
    d = types.SimpleNamespace()
    d.name, d.plan, d.home_pad, d.lost, d.replaced = name, PLAN, pad, set(), {}
    d.clock = Clock()
    d.table = NeighbourTable(1.0)
    d.trickle_rank = lambda n: SortieMixin.trickle_rank(d, n)
    d.landing_order = lambda: SortieMixin.landing_order(d)
    return d


def test_pad_gate_waits_for_a_close_pad_and_not_for_a_paired_one():
    order = PLAN.trickle_order
    a, b = order[0], order[2]                                      # not neighbours in the order
    d = drone_for_gate(b, PLAN.home_pads[b])
    pa = PLAN.home_pads[a]
    hear(d.table, a, "landing", 999.9, pad=list(pa))
    close = math.dist(pa, PLAN.home_pads[b]) < 24
    assert (SortieMixin.pad_busy(d) is not None) == close
    c = order[1]                                                   # neighbour: a paired pad
    d2 = drone_for_gate(c, PLAN.home_pads[c])
    hear(d2.table, a, "landing", 999.9, pad=list(pa))
    assert SortieMixin.pad_busy(d2) is None


def test_pad_gate_earlier_drone_waiting_goes_first():
    order = PLAN.trickle_order
    a = order[0]
    b = next(n for n in order[2:] if math.dist(PLAN.home_pads[n], PLAN.home_pads[a]) < 24)
    d = drone_for_gate(b, PLAN.home_pads[b])
    hear(d.table, a, "at_gate", 999.9, pad=list(PLAN.home_pads[a]))
    assert SortieMixin.pad_busy(d).startswith("first:")
    d2 = drone_for_gate(a, PLAN.home_pads[a])
    hear(d2.table, b, "at_gate", 999.9, pad=list(PLAN.home_pads[b]))
    assert SortieMixin.pad_busy(d2) is None                        # the later one waits, not us


def gcs_stub():
    g = SortieGcs.__new__(SortieGcs)
    g.plan, g.mcfg, g.cfg, g.params = PLAN, CFG["mission"], CFG, PARAMS
    g.table, g.lost, g.team, g.replacement = NeighbourTable(1.0), {}, None, None
    g.drones = list(PLAN.launch_order) + PLAN.spares
    g.role_of = dict(PLAN.roles)
    g.name = "GCS"
    g._last_cmd = {}
    g.sent = []
    g.command = lambda key, payload, now: g.sent.append(payload)
    g.log = types.SimpleNamespace(event=lambda *a, **k: None)
    # every drone heard continuously since 990 s (the evidence the confirmation rule needs)
    g._contact_since = {n: 990.0 for n in list(PLAN.roles) + PLAN.spares}
    return g


SURV = {i: PLAN.name_of("surveyor", i) for i in range(9)}


def all_heard(g, t):
    for k in range(4):
        hear(g.table, RELAYS[k], "on_station", t, slot=k)
    for i in range(9):
        hear(g.table, SURV[i], "sweeping", t, role="surveyor", slot=i)


def test_gcs_confirms_a_single_silent_relay_after_3s_only():
    g = gcs_stub()
    all_heard(g, 1000.0)
    hear(g.table, RELAYS[1], "on_station", 997.5, slot=1)
    g.watch_losses(1000.0)
    assert not g.lost                                              # 2.5 s: not yet
    all_heard(g, 1000.6)
    hear(g.table, RELAYS[1], "on_station", 997.5, slot=1)
    hear(g.table, SURV[0], "ready", 997.0, role="surveyor", slot=0)   # on its pad, 3.6 s quiet: not lost
    g.watch_losses(1000.6)
    assert list(g.lost) == [RELAYS[1]]


def test_gcs_never_confirms_a_drone_next_to_a_silent_neighbour():
    g = gcs_stub()
    all_heard(g, 1000.0)
    for k in (1, 2):
        hear(g.table, RELAYS[k], "on_station", 995.0, slot=k)    # two silent next to each other
    g.watch_losses(1000.0)
    assert not g.lost


def test_gcs_never_confirms_a_silent_tail():
    """A relay dies at a turn: everyone beyond it is cut off for a few seconds. Only the run
    of one silent drone with heard drones beyond it is confirmed (Stage 1 3d.1)."""
    g = gcs_stub()
    all_heard(g, 1000.0)
    for k in (2, 3):
        hear(g.table, RELAYS[k], "on_station", 995.0, slot=k)
    for i in range(9):
        hear(g.table, SURV[i], "sweeping", 995.0, role="surveyor", slot=i)
    g.watch_losses(1000.0)
    assert not g.lost                                              # out of contact, not dead
    for k in (3,):                                                 # the chain heals
        hear(g.table, RELAYS[k], "on_station", 1000.0, slot=k)
    hear(g.table, RELAYS[1], "on_station", 1000.0, slot=1)
    for i in range(9):
        hear(g.table, SURV[i], "sweeping", 1000.0, role="surveyor", slot=i)
    g.watch_losses(1000.0)
    assert not g.lost                                              # R3 only just reconnected
    for t in (1001.5, 1003.1):                                     # the chain stays healed
        all_heard(g, t)
        hear(g.table, RELAYS[2], "on_station", 995.0, slot=2)
        g.watch_losses(t)
    assert list(g.lost) == [RELAYS[2]]


def test_gcs_finds_a_drone_heard_again():
    g = gcs_stub()
    g.lost[RELAYS[2]] = 990.0
    hear(g.table, RELAYS[2], "on_station", 995.0, slot=2)
    g.watch_losses(995.1)
    assert RELAYS[2] not in g.lost
    assert any(m.get("cmd") == "FOUND" and m.get("name") == RELAYS[2] and "v" in m for m in g.sent)   # + version (decision 81)


def test_surveyors_east_of_a_failed_one_close_up_one_lane():
    from mission.agents.sortie import SortieSurveyor
    sv = SortieSurveyor.__new__(SortieSurveyor)
    sv.name, sv.plan, sv.mcfg, sv.index, sv.t0 = SURV[6], PLAN, CFG["mission"], 6, 990.0
    sv.table, sv.lost = NeighbourTable(1.0), set()
    sv.relay_names = dict(RELAYS)
    for i in range(9):
        if i != 6:
            hear(sv.table, SURV[i], "sweeping", 999.9, role="surveyor", slot=i)
    for k in range(4):
        hear(sv.table, RELAYS[k], "on_station", 999.9, slot=k)
    assert sv.lane_rank(1000.0) == 6
    hear(sv.table, SURV[4], "sweeping", 998.5, role="surveyor", slot=4)     # silent 1.4 s
    assert sv.lane_rank(1000.0) == 6                                         # not yet (3 s, BER)
    hear(sv.table, SURV[4], "sweeping", 996.5, role="surveyor", slot=4)     # silent 3.4 s
    assert sv.lane_rank(1000.0) == 6           # review 1 problem 12: silence alone never closes up
    sv.lost.add(SURV[4])                                                     # the GCS confirms LOST
    assert sv.lane_rank(1000.0) == 5
    sv.lost.discard(SURV[4])
    hear(sv.table, SURV[4], "sweeping", 989.5, role="surveyor", slot=4)     # silent 10.5 s, no LOST
    assert sv.lane_rank(1000.0) == 5           # decision 88: cut off from the GCS, act alone
    hear(sv.table, SURV[4], "sweeping", 996.5, role="surveyor", slot=4)
    sv.t0 = None
    assert sv.lane_rank(1000.0) == 6                                         # before START: the plan


def test_a_cut_off_west_part_of_the_line_does_not_shift_lanes():
    from mission.agents.sortie import SortieSurveyor
    sv = SortieSurveyor.__new__(SortieSurveyor)
    sv.name, sv.plan, sv.mcfg, sv.index, sv.t0 = SURV[6], PLAN, CFG["mission"], 6, 990.0
    sv.table, sv.lost, sv.relay_names = NeighbourTable(1.0), set(), dict(RELAYS)
    for i in range(9):                                             # S0..S3 and the relays: cut off
        hear(sv.table, SURV[i], "sweeping", 996.0 if i < 4 else 999.9, role="surveyor", slot=i)
    for k in range(4):
        hear(sv.table, RELAYS[k], "on_station", 996.0, slot=k)
    assert sv.lane_rank(1000.0) == 6                               # review 1 problem 12: nobody
    hear(sv.table, SURV[4], "sweeping", 996.0, role="surveyor", slot=4)        # confirmed LOST:
    hear(sv.table, SURV[5], "sweeping", 996.0, role="surveyor", slot=5)        # no lane shift
    assert sv.lane_rank(1000.0) == 6
    for i in range(6):                                             # 11 s later, still cut off:
        hear(sv.table, SURV[i], "sweeping", 989.0, role="surveyor", slot=i)    # (decision 88) only
    for k in range(4):                                             # S5, our silent neighbour,
        hear(sv.table, RELAYS[k], "on_station", 989.0, slot=k)     # counts as gone
    assert sv.lane_rank(1000.0) == 5


def test_both_halves_of_a_split_chain_suspect_only_the_dead_relay():
    """Relay 2 dies at a turn: the chain splits. Relays 0, 1 hear the GCS and each other;
    relay 3 hears the line. Both sides must count {0, 1, 3} and re-space for 3."""
    r0 = relay(0)
    hear(r0.table, "GCS", "running", 999.95, role="gcs")
    hear(r0.table, RELAYS[1], "on_station", 999.95, slot=1)
    for k in (2, 3):
        hear(r0.table, RELAYS[k], "on_station", 998.5, slot=k)
    for i in range(9):
        hear(r0.table, SURV[i], "sweeping", 998.5, role="surveyor", slot=i)
    assert r0.counted_relays(1000.0) == [0, 1, 3]
    r3 = relay(3)
    hear(r3.table, "GCS", "running", 998.5, role="gcs")
    for k in (0, 1, 2):
        hear(r3.table, RELAYS[k], "on_station", 998.5, slot=k)
    for i in range(9):
        hear(r3.table, SURV[i], "sweeping", 999.95, role="surveyor", slot=i)
    assert r3.counted_relays(1000.0) == [0, 1, 3]


def test_drones_on_the_two_tracks_do_not_wait_for_each_other():
    """Dry run s1: two relays launched side by side on the tracks y = -12 / +12 each saw the
    other as 'the drone ahead' (follow_lateral_m was 26 > 24) and both waited 925 s."""
    from mission.path import Path, follow_speed_cap
    m = CFG["mission"]
    path = Path([(-362.0, -12.0), (-300.0, -12.0)], 9.5, m["lateral_accel_mps2"])
    other = {"r1": (-358.0, 12.0, 45.0, 0.0, 0.0, 0.0)}
    cap = follow_speed_cap(path, 0.0, (-362.0, -12.0, 45.0), other, PARAMS["R_SAFE"], CFG["accel_mps2"],
                           m["follow_margin_m"], m["follow_reaction_s"], m["follow_lateral_m"],
                           m["follow_vertical_m"], CFG["fleet"]["airborne_above_m"])
    assert cap >= 9.5 - 1e-6
    assert 2 * m["track_m"] > m["follow_lateral_m"] >= PARAMS["R_SAFE"]


def test_gcs_times_sortie_2_from_its_real_groups_with_a_replacement():
    """A spare replacing a lost relay launches from its own column 3/4 pad (no pair): one more
    launch group, so the GCS starts sortie 2 earlier to keep the line sweeping by ~1790 s."""
    from mission.agents.sortie_gcs import SortieGcs
    plan = plan_mission(CFG, PARAMS, kit_manifest(14), t_start=100.0)
    g = gcs_stub()
    g.plan, g.tl, g.k = plan, plan.sorties["timeline"], 1
    g.formation = list(plan.launch_order)
    g.home_pad = {n: tuple(p) for n, p in plan.home_pads.items()}
    g.spares, g.replaced = list(plan.spares), {}
    g.st = lambda n: "ready" if n not in plan.spares else "ground"
    clean = SortieGcs.prepare_next_sortie(g, 1200.0)
    assert clean["launch_at"] == pytest.approx(plan.sorties["timeline"]["s2"]["launch_abs"], abs=1.0)
    g2 = gcs_stub()
    g2.plan, g2.tl, g2.k = plan, plan.sorties["timeline"], 1
    g2.formation = list(plan.launch_order)
    g2.home_pad = {n: tuple(p) for n, p in plan.home_pads.items()}
    g2.spares, g2.replaced = list(plan.spares), {}
    g2.st = lambda n: "ready" if n not in plan.spares else "ground"
    dead = plan.name_of("relay", 1)
    g2.lost = {dead: 600.0}
    rep = SortieGcs.prepare_next_sortie(g2, 1200.0)
    assert g2.replaced == {dead: plan.spares[0]} and [plan.spares[0]] in rep["groups"]
    assert len(rep["groups"]) == len(clean["groups"]) + 1
    assert rep["launch_at"] < clean["launch_at"] - 20
    assert rep["launch_at"] + rep["sweep_limit_rel"] >= CFG["mission"]["last_marker_s"] + plan.sorties["timeline"]["cycle_s"]


def test_a_far_relay_moves_along_the_chain_path_not_across_the_corner():
    from mission.chain import length
    from mission.mission_plan import _project
    r = relay(1, t0=0.0)
    for k in (0, 2, 3):
        hear(r.table, RELAYS[k], "on_station", 99.9, slot=k)
    r.clock.t = 100.0
    end = r.line_end(100.0)
    path = PLAN.relay_geo.path(end)
    assert len(path) > 2                                           # bent (the line is far out)
    r.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(x=-320.0, y=4.0, z=20.0))
    (x, y, z), v, _rank, _n = r.relay_target(100.0)
    s_me = _project(path, (-320.0, 4.0))
    assert abs(_project(path, (x, y)) - s_me) <= 15.0 + 0.5        # at most 15 m along the path
    assert PLAN.fence.inside(x, y)
    assert math.hypot(*v) > 1.0                                    # keeps the place's own speed


def test_relays_follow_the_west_surveyor_when_it_is_held_up():
    r = relay(1, t0=0.0)
    r.clock.t = 30.0
    sched_end = r.line_end(30.0)
    hear(r.table, PLAN.westmost, "sweeping", 29.9, role="surveyor", slot=0, x=PLAN.x_near, y=sched_end[1] - 5.0)
    assert r.line_end(30.0) == pytest.approx(sched_end)            # 5 m off: the schedule
    hear(r.table, PLAN.westmost, "sweeping", 29.95, role="surveyor", slot=0, x=PLAN.x_near, y=sched_end[1] - 60.0)
    assert r.line_end(30.0)[1] == pytest.approx(sched_end[1] - 60.0, abs=0.5)   # held up: its own position


def test_gcs_loses_a_silent_drone_on_its_pad_after_10s():
    g = gcs_stub()
    all_heard(g, 1000.0)
    hear(g.table, SURV[3], "ground", 991.0, role="surveyor", slot=3)
    g.watch_losses(1000.0)
    assert SURV[3] not in g.lost
    hear(g.table, SURV[3], "ground", 989.0, role="surveyor", slot=3)
    g.watch_losses(1000.0)
    assert SURV[3] in g.lost


def test_gcs_ignores_the_heartbeat_burst_when_a_split_chain_reconnects():
    """After a gap, heartbeats of the reconnected drones arrive within a fraction of a second;
    one that arrives last must not look 'single silent with heard neighbours'."""
    g = gcs_stub()
    all_heard(g, 1000.0)
    for i in (4, 6):
        g._contact_since.pop(SURV[i], None)                      # just heard again after a gap
    hear(g.table, SURV[5], "sweeping", 996.0, role="surveyor", slot=5)
    g.watch_losses(1000.0)
    assert not g.lost
    g.watch_losses(1003.5)                                         # neighbours steady 3.5 s now
    all_heard(g, 1003.5)
    hear(g.table, SURV[5], "sweeping", 996.0, role="surveyor", slot=5)
    g.watch_losses(1003.6)
    assert list(g.lost) == [SURV[5]]


def test_relays_never_ask_for_a_line_end_beyond_the_turn_rows():
    r = relay(1, t0=0.0)
    # just before the north turn (the line slows to stop at +y_turn), the west surveyor is
    # held up 30 m behind and heard moving north at 9 m/s: 2 s ahead must not pass +y_turn
    t_turn = r.near_route.starts[1]
    r.clock.t = t_turn - 1.0
    y_s = r.line_end(r.clock.t)[1]
    hear(r.table, PLAN.westmost, "sweeping", r.clock.t - 0.1, role="surveyor", slot=0, x=PLAN.x_near, y=y_s - 30.0)
    r.table._rows[PLAN.westmost].vy = 9.0
    for dt in (-2.0, 0.0, 2.0, 4.0):
        y = r.line_end(r.clock.t, dt)[1]
        assert abs(y) <= PLAN.y_turn + 1e-6
    r.relay_target(r.clock.t)                                     # no PlanError


def test_a_confirmed_lost_relay_stays_a_placeholder_for_the_neighbour_test():
    """After the GCS confirms relay 2 lost, relay 3 (still cut off) must not become 'silent next
    to a heard neighbour' for relays 0 and 1 (the count flapped 3-2-1 in a dry run)."""
    r0 = relay(0)
    r0.lost.add(RELAYS[2])
    hear(r0.table, "GCS", "running", 999.95, role="gcs")
    hear(r0.table, RELAYS[1], "on_station", 999.95, slot=1)
    hear(r0.table, RELAYS[2], "on_station", 990.0, slot=2)        # crashed long ago: gone
    hear(r0.table, RELAYS[3], "on_station", 998.5, slot=3)        # cut off
    for i in range(9):
        hear(r0.table, SURV[i], "sweeping", 998.5, role="surveyor", slot=i)
    assert r0.counted_relays(1000.0) == [0, 1, 3]


def test_next_sortie_forms_the_line_without_the_lost_surveyors_lane():
    from mission.agents.sortie import SortieSurveyor
    sv = SortieSurveyor.__new__(SortieSurveyor)
    sv.name, sv.plan, sv.mcfg, sv.index, sv.t0 = SURV[6], PLAN, CFG["mission"], 6, None
    sv.table, sv.lost, sv.relay_names = NeighbourTable(1.0), {SURV[4]}, dict(RELAYS)
    assert sv.lane_rank(1000.0) == 5


def test_along_path_re_spacing_slows_round_the_corridor_exit():
    r = relay(3, t0=0.0)
    for k in (0, 1, 2):
        hear(r.table, RELAYS[k], "on_station", 99.9, slot=k)
    r.clock.t = 100.0
    path = PLAN.relay_geo.path(r.line_end(100.0))
    assert len(path) > 2
    corner = path[1]                                               # the corridor exit (bend)
    r.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(x=corner[0] - 8.0, y=corner[1] * 0.9, z=20.0))
    (x, y, z), v, _r, _n = r.relay_target(100.0)
    assert math.dist((x, y), (corner[0] - 8.0, corner[1] * 0.9)) > 1.0   # along-path mode
    assert math.hypot(*v) == pytest.approx(CFG["mission"]["respace_corner_mps"])


def test_new_place_keeps_clear_of_a_suspected_relay_until_it_is_confirmed():
    from mission.mission_plan import _project
    r = relay(2)
    r.clock.t = 1000.0
    for k in (0, 1):
        hear(r.table, RELAYS[k], "on_station", 999.95, slot=k)
    for i in range(9):
        hear(r.table, SURV[i], "sweeping", 999.95, role="surveyor", slot=i)
    end = r.line_end(1000.0)
    p3 = PLAN.relay_geo.point(end, 3, 4)
    hear(r.table, RELAYS[3], "on_station", 998.5, slot=3, x=p3[0], y=p3[1])     # silent 1.5 s
    assert r.counted_relays(1000.0) == [0, 1, 2]
    (x, y, _z), _v, rank, n = r.relay_target(1000.0)
    path = PLAN.relay_geo.path(end)
    gap = abs(_project(path, (x, y)) - _project(path, p3[:2]))
    assert (rank, n) == (2, 3) and gap >= PARAMS["R_SAFE"] + CFG["mission"]["relay_sep_extra_m"] - 0.5
    # relay 1 computes the SAME adjusted set: it stays >= 25 m (along the path) from relay 2
    r1 = relay(1)
    r1.clock.t = 1000.0
    r1.table = r.table
    hear(r1.table, RELAYS[2], "on_station", 999.95, slot=2)
    (x1, y1, _z), _v, rank1, _n = r1.relay_target(1000.0)
    assert rank1 == 1 and _project(path, (x, y)) - _project(path, (x1, y1)) >= 25.0 - 0.5
    r.lost.add(RELAYS[3])
    hear(r.table, RELAYS[3], "on_station", 997.5, slot=3, x=p3[0], y=p3[1])     # confirmed, stale
    (x2, y2, _z), _v, _r, _n = r.relay_target(1000.0)
    assert math.dist((x2, y2), (x, y)) > 1.0                                    # now free


def test_relays_pass_a_suspected_relay_last_heard_well_below_working_height():
    """Review 1, problem 10: a suspected relay whose last heartbeat is well below the working
    height is falling or down: the others need not keep 25 m (along the path) clear of it."""
    r = relay(2)
    r.clock.t = 1000.0
    for k in (0, 1):
        hear(r.table, RELAYS[k], "on_station", 999.95, slot=k)
    for i in range(9):
        hear(r.table, SURV[i], "sweeping", 999.95, role="surveyor", slot=i)
    end = r.line_end(1000.0)
    p3 = PLAN.relay_geo.point(end, 3, 4)
    hear(r.table, RELAYS[3], "on_station", 998.5, slot=3, x=p3[0], y=p3[1])     # silent, at 20 m
    held = r.relay_target(1000.0)[0]
    hear(r.table, RELAYS[3], "on_station", 998.5, slot=3, x=p3[0], y=p3[1],
         z=PLAN.relay_geo.alt - CFG["mission"]["suspect_pass_below_m"] - 1.0)   # silent, sinking
    free = r.relay_target(1000.0)[0]
    r.lost.add(RELAYS[3])
    hear(r.table, RELAYS[3], "on_station", 997.5, slot=3, x=p3[0], y=p3[1])     # confirmed, stale
    confirmed = r.relay_target(1000.0)[0]
    assert math.dist(held[:2], free[:2]) > 1.0                      # no longer kept clear of it
    assert math.dist(free[:2], confirmed[:2]) < 0.5                 # same place as once confirmed


def test_hold_ignores_a_drone_we_pass_at_a_safe_distance_but_not_one_ahead():
    from mission.agents.sortie import SortieSurveyor
    sv = SortieSurveyor.__new__(SortieSurveyor)
    sv.name, sv.plan, sv.mcfg, sv.cfg, sv.params = SURV[0], PLAN, CFG["mission"], CFG, PARAMS
    sv.table, sv.lost = NeighbourTable(1.0), set()
    sv.clock = Clock()
    sv.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(
        x=-221.4, y=-72.0, z=20.0, vx=0.0, vy=9.5, vz=0.0))
    hear(sv.table, RELAYS[2], "on_station", 999.95, slot=2, x=-246.0, y=-55.0)   # 25 m to the side
    sv._guard_intent = (0.0, 9.5, 0.0)
    assert RELAYS[2] not in sv.others(1000.0, True)
    hear(sv.table, RELAYS[2], "on_station", 999.95, slot=2, x=-228.0, y=-45.0)   # in our way
    assert RELAYS[2] in sv.others(1000.0, True)
    sv._guard_intent = None
    hear(sv.table, RELAYS[2], "on_station", 999.95, slot=2, x=-246.0, y=-55.0)
    assert RELAYS[2] in sv.others(1000.0, True)                                   # following etc.: all


def test_mid_sweep_replacement_grant_carries_the_sweep_start():
    g = gcs_stub()
    g.t0, g.turns = 1767.0, None
    g.home_pad = {n: tuple(p) for n, p in PLAN.home_pads.items()}
    info = g.replace_info(3, RELAYS[3])
    assert info["t0"] == 1767.0 and info["mid_sweep"] and info["key"] == 3


def test_a_lagging_surveyor_stops_short_by_its_lag():
    from mission.agents.sortie import SortieSurveyor
    from mission.sweep import PassResync
    sv = SortieSurveyor.__new__(SortieSurveyor)
    sv.resync = PassResync(0.5)
    sv.resync.anchor(1, (0.0, -229.0), (0.0, 229.0), (0.0, -229.0), (0.0, -267.0))   # 38 m behind
    assert sv.stop_point(0.0, 229.0) == pytest.approx((0.0, 191.0))
    sv.resync.lag = 0.2
    assert sv.stop_point(0.0, 229.0) == (0.0, 229.0)
    assert CFG["speed_mps"] + CFG["mission"]["catchup_mps"] <= CFG["speed_limit_mps"]


def test_follower_beside_a_short_sideways_leg_is_not_taken_as_ahead():
    from mission.agents.sortie import SortieSurveyor
    from mission.path import Path, PathFlight
    params = dict(PARAMS, R_SAFE=15.0)
    sv = SortieSurveyor.__new__(SortieSurveyor)
    sv.name, sv.plan, sv.mcfg, sv.cfg, sv.params, sv.fcfg = SURV[2], PLAN, CFG["mission"], CFG, params, CFG["fleet"]
    sv.table, sv.lost, sv.brake_accel = NeighbourTable(1.0), set(), CFG["accel_mps2"]
    sv.clock = Clock()
    sv.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(x=-326.0, y=-5.48, z=45.0, vx=0, vy=0, vz=0))
    hear(sv.table, SURV[1], "to_pad", 999.95, role="surveyor", slot=1, x=-305.3, y=-8.25, z=45.0)
    path = Path([(-326.0, -5.48), (-326.0, -12.0)], 5.0, 2.0)
    assert sv.follow_cap(path, PathFlight(path, 1.5, 1.0)) > 4.9


def test_re_spacing_never_aims_straight_across_the_corridor_exit_corner():
    r = relay(0, t0=0.0)
    for k in (1, 2, 3):
        hear(r.table, RELAYS[k], "on_station", 99.9, slot=k)
    r.clock.t = 100.0
    me = (-244.0, 30.0)                                            # forest side, beside the exit
    r.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(x=me[0], y=me[1], z=20.0))
    (x, y, z), v, rank, _n = r.relay_target(100.0)
    assert rank == 0 and math.dist(me, (x, y)) > 0.5               # moving (along-path mode)
    assert PLAN.fence.segment_inside(me, (x, y), 3.0)              # the straight line stays inside
    assert PLAN.fence.segment_inside(me, (x, y), CFG["mission"]["respace_fence_m"])   # decision 73: 5 m
    d = math.dist(me, (x, y))
    assert (v[0] * (x - me[0]) + v[1] * (y - me[1])) / (d * math.hypot(*v)) > 0.99   # flies AT that point


def test_after_the_recall_the_relay_count_never_grows():
    r = relay(2)
    for k in (0, 1):
        hear(r.table, RELAYS[k], "on_station", 999.8, slot=k)
    hear(r.table, RELAYS[3], "outbound", 999.8, slot=3)           # the spare, still flying out
    assert r.counted_relays(1000.0) == [0, 1, 2]
    r.stop_after = 1000.5                                          # RECALL
    assert r.counted_relays(1000.0) == [0, 1, 2]
    r.clock.t = 1001.0
    for k in (0, 1):
        hear(r.table, RELAYS[k], "on_station", 1000.9, slot=k)
    hear(r.table, RELAYS[3], "waiting_home", 1000.9, slot=3)      # the spare stopped near the chain
    assert r.counted_relays(1001.0) == [0, 1, 2]                   # no re-spacing during the stop
    hear(r.table, RELAYS[1], "on_station", 999.8, slot=1)          # a relay lost during the stop
    assert r.counted_relays(1001.0) == [0, 2]                      # ... still counts down
    r.reset_sortie()
    r.stop_after = None
    hear(r.table, RELAYS[1], "on_station", 1000.9, slot=1)
    hear(r.table, RELAYS[3], "on_station", 1000.9, slot=3)
    assert r.counted_relays(1001.0) == [0, 1, 2, 3]                # next sortie: counted again


def test_gcs_waits_10s_before_losing_a_drone_in_transit():
    g = gcs_stub()
    all_heard(g, 1000.0)
    hear(g.table, SURV[8], "outbound", 996.8, role="surveyor", slot=8, z=45.0)   # 3.2 s quiet
    g.watch_losses(1000.0)
    assert SURV[8] not in g.lost                                   # packet loss, not a crash
    hear(g.table, SURV[8], "outbound", 989.5, role="surveyor", slot=8, z=45.0)   # 10.5 s quiet
    g.watch_losses(1000.0)
    assert SURV[8] in g.lost


def test_a_replacing_spare_keeps_the_lost_relays_place_in_the_landing_order():
    g = gcs_stub()
    dead, spare = RELAYS[2], PLAN.spares[0]
    g.replaced = {}
    g.lost[dead] = 990.0
    g.replacement = [spare, dead, 2, 990.0]
    order = g.landing_order()
    assert spare in order and dead not in order
    assert order.index(spare) < order.index(RELAYS[1]) < order.index(RELAYS[0])   # outermost first
    # briefly out of contact: LOST, then FOUND -> still the replacement
    all_heard(g, 1000.0)
    hear(g.table, spare, "outbound", 989.0, slot=2, z=45.0)
    g.watch_losses(1000.0)
    assert spare in g.lost and g.replacement is None
    hear(g.table, spare, "outbound", 1000.5, slot=2, z=45.0)
    g.watch_losses(1000.6)
    assert spare not in g.lost and g.replacement[0] == spare
    assert g.landing_order().index(spare) < g.landing_order().index(RELAYS[1])


def test_giving_way_never_descends_onto_a_drone_below():
    r = relay(2)
    r.cfg, r.fcfg = CFG, CFG["fleet"]
    r.log = types.SimpleNamespace(event=lambda *a, **k: None)
    r.clock.t = 1000.0
    r.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(x=-304.3, y=8.4, z=45.0, vx=0, vy=0, vz=0))
    r.own_position = lambda: (-304.3, 8.4, 45.0)
    assert r.give_way_height(20.0) == 20.0                         # nobody below: back down
    hear(r.table, RELAYS[0], "waiting_home", 999.9, slot=0, x=-298.9, y=9.1, z=20.0)
    assert r.give_way_height(20.0) == 45.0                         # relay 0 below: stay up


def test_gcs_postpones_start_until_every_formation_drone_holds_t0():
    g = gcs_stub()
    g.mcfg = dict(CFG["mission"], start_confirm_s=3.0)             # the mechanism (OFF in mission.yaml, decision 74)
    g.k, g.t0, g.t0s, g.phase = 2, 1000.0, {2: 1000.0}, "start"
    g.formation = list(PLAN.roles)
    for n in g.formation:
        hear(g.table, n, "on_station", 996.9, role=PLAN.roles[n][0], slot=PLAN.roles[n][1])
        g.table.get(n).extra.update(sortie=2, t0=1000.0)
    late = SURV[8]
    g.table.get(late).extra["t0"] = None                           # never heard START
    g.phase_start(996.0)                                           # 4 s before t0: still waiting
    assert g.t0 == 1000.0
    g.phase_start(997.1)                                           # 2.9 s before t0: postpone
    assert g.t0 == pytest.approx(997.1 + CFG["mission"]["start_lead_s"])
    assert g.sent[-1] == {"cmd": "START", "t0": g.t0, "sortie": 2}
    for n in g.formation:
        g.table.get(n).extra["t0"] = g.t0                          # everyone confirms the new t0
    g.phase_start(g.t0 - 2.0)
    assert g.t0 == pytest.approx(997.1 + CFG["mission"]["start_lead_s"])   # no second postpone


def test_a_drone_takes_a_later_start_only_before_it_has_started():
    from mission.agents.sortie import SortieSurveyor as SS
    sv = SS.__new__(SS)
    sv.name, sv.k, sv.t0, sv.stop_after, sv.lost, sv.extra = SURV[3], 2, None, None, set(), {}
    sv.grants, sv.turns, sv.reported = set(), {}, set()
    sv.clock = Clock()
    sv.clock.t = 990.0
    sv.log = types.SimpleNamespace(event=lambda *a, **k: None)
    sv._battery_tick = lambda: None
    sv.resend_reports = lambda now: None
    box = []
    sv.messages = lambda: box.pop(0) if box else []
    cmd = lambda t0: [types.SimpleNamespace(type="COMMAND", payload={"cmd": "START", "t0": t0, "sortie": 2})]
    box.append(cmd(1000.0)); sv.poll()
    assert sv.t0 == 1000.0 and sv.extra["t0"] == 1000.0
    box.append(cmd(1005.0)); sv.poll()                             # postponed before we started
    assert sv.t0 == 1005.0
    sv.clock.t = 1006.0                                            # started
    box.append(cmd(1012.0)); sv.poll()
    assert sv.t0 == 1005.0                                         # too late: keep ours


def test_a_silent_sweeping_surveyor_on_schedule_is_where_the_schedule_puts_it():
    r = relay(2, t0=1000.0)
    sv0 = PLAN.westmost
    _x, y_then, *_ = r.near_route.ref(10.0)
    hear(r.table, sv0, "sweeping", 1010.0, role="surveyor", slot=0, x=PLAN.x_near, y=y_then)
    r.clock.t = 1018.0                                             # 8 s silent
    _x, y_now, _vx, vy_now, *_ = r.near_route.ref(18.0)
    est = r.others(1018.0, True)[sv0]
    assert est[1] == pytest.approx(y_now) and est[4] == pytest.approx(vy_now)
    # a surveyor that was OFF the schedule when last heard (held up) stays where it was
    hear(r.table, sv0, "sweeping", 1010.5, role="surveyor", slot=0, x=PLAN.x_near, y=y_then - 30.0)
    est = r.others(1018.0, True)[sv0]
    assert abs(est[1] - (y_then - 30.0)) < 25.0 and est[4] == 0.0



def test_start_is_never_postponed_with_the_mission_config():
    g = gcs_stub()
    g.k, g.t0, g.t0s, g.phase = 2, 1000.0, {2: 1000.0}, "start"
    g.formation = list(PLAN.roles)
    g.phase_start(997.1)                                           # nobody confirmed: still no postponement
    assert g.t0 == 1000.0 and CFG["mission"]["start_lead_s"] >= 8.0


def test_a_relay_beside_the_exit_never_flies_round_the_corner_while_a_relay_is_suspected():
    T = 1015.0
    r = relay(1)
    r.clock.t = T
    for k in (2, 3):
        hear(r.table, RELAYS[k], "on_station", T - 0.05, slot=k)
    for i in range(9):
        hear(r.table, SURV[i], "sweeping", T - 0.05, role="surveyor", slot=i)
    end = r.line_end(T)
    p0 = PLAN.relay_geo.point(end, 0, 4)
    hear(r.table, RELAYS[0], "on_station", T - 1.5, slot=0, x=p0[0], y=p0[1])     # silent 1.5 s
    assert r.counted_relays(T) == [1, 2, 3]
    me = (-244.0, 30.0)                                            # forest, beside the exit
    r.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(x=me[0], y=me[1], z=20.0))
    (x, y, _z), v, rank, n = r.relay_target(T)
    assert (rank, n) == (0, 3)
    assert PLAN.fence.segment_inside(me, (x, y), 4.0)              # decision 75


def test_a_hold_on_a_path_brakes_the_governor():
    import threading
    from mission.agents.sortie import SortieSurveyor
    sv = SortieSurveyor.__new__(SortieSurveyor)
    sv.name, sv.mcfg, sv.cfg, sv.fcfg = SURV[2], CFG["mission"], CFG, CFG["fleet"]
    sv.clock = Clock()
    sv.clock.t = 100.0
    sv.stop_event = threading.Event()
    calls = []
    tel = types.SimpleNamespace(x=-290.0, y=10.0, z=45.0, vx=-7.0, vy=-1.0, vz=0.0, speed=7.07)
    sv.drone = types.SimpleNamespace(telemetry=lambda: tel,
                                     motion=types.SimpleNamespace(smoothing_s=1.0, rate_hz=5.0))

    def brake():
        calls.append("brake")
        sv.stop_event.set()
    def send(*a, **k):
        calls.append("send")
        sv.stop_event.set()
    sv.gov = types.SimpleNamespace(brake=brake, send=send)
    sv.poll = lambda: None
    sv.guard = lambda intent: True                                 # held
    sv.follow_cap = lambda path, flight: math.inf
    sv.follow_ticks = 0
    sv.step = lambda r: r
    sv._sleep_tick = lambda rate: None
    sv._fly_path_inner([(-330.0, 5.0)], 45.0, None, 8.5, 2.5, None)
    assert calls == ["brake"]


def test_start_and_recall_travel_in_neighbours_heartbeats():
    from mission.agents.sortie import SortieSurveyor as SS
    sv = SS.__new__(SS)
    sv.name, sv.k, sv.t0, sv.stop_after, sv.extra = SURV[8], 2, None, None, {}
    sv.table = NeighbourTable(1.0)
    sv.clock = Clock()
    sv.clock.t = 1000.0
    sv.log = types.SimpleNamespace(event=lambda *a, **k: None)
    hear(sv.table, SURV[7], "sweeping", 999.9, role="surveyor", slot=7)
    sv.table.get(SURV[7]).extra.update(sortie=1, t0=500.0, recall=600.0)      # the last sortie: ignored
    sv.gossip_commands()
    assert sv.t0 is None and sv.stop_after is None
    sv.table.get(SURV[7]).extra.update(sortie=2, t0=990.0, recall=None)
    sv.gossip_commands()
    assert sv.t0 == 990.0 and sv.stop_after is None and sv.extra["t0"] == 990.0
    sv.table.get(SURV[7]).extra["recall"] = 1100.0
    sv.gossip_commands()
    assert sv.stop_after == 1100.0 and sv.extra["recall"] == 1100.0


def test_the_lane_is_frozen_after_the_recall(monkeypatch):
    from mission.agents.sortie import SortieSurveyor as SS
    from mission.agents.flight import MissionDrone
    sv = SS.__new__(SS)
    sv.name, sv.plan, sv.index, sv.lane_now, sv.extra = SURV[8], PLAN, 8, 8, {}
    sv.x = PLAN.lane_x[8]
    sv.state, sv.stop_after = "stopping", 1000.0
    sv.clock = Clock()
    sv.log = types.SimpleNamespace(event=lambda *a, **k: None)
    sv.lane_rank = lambda now: 4                                   # flapping rank (heavy loss)
    sv.lane_floor = lambda now: 0                                  # nobody heard to the west
    sent = []
    monkeypatch.setattr(MissionDrone, "send_checked", lambda self, x, y, z, **k: sent.append(x))
    sv.send_checked(PLAN.lane_x[8], -229.0, 20.0, velocity=(0, 0, 0))
    assert sent == [PLAN.lane_x[8]] and sv.lane_now == 8
    sv.stop_after = None                                           # while sweeping: ranks apply ...
    sv.state = "sweeping"
    sv.mcfg = CFG["mission"]
    sv.clock.t = 1000.0
    sv.send_checked(PLAN.lane_x[8], -229.0, 20.0, velocity=(0, 0, 0))
    assert sent[-1] == PLAN.lane_x[8]                              # ... once settled (decision 79)
    sv.clock.t = 1000.0 + CFG["mission"]["lane_settle_s"]
    sv.send_checked(PLAN.lane_x[8], -229.0, 20.0, velocity=(0, 0, 0))
    assert sent[-1] == PLAN.lane_x[4]
    sv.lane_rank = lambda now: 7                                   # a flip back and forth
    sv.clock.t += 0.5
    sv.send_checked(PLAN.lane_x[8], -229.0, 20.0, velocity=(0, 0, 0))
    sv.lane_rank = lambda now: 4
    sv.clock.t += 0.5
    sv.send_checked(PLAN.lane_x[8], -229.0, 20.0, velocity=(0, 0, 0))
    assert sent[-2:] == [PLAN.lane_x[4], PLAN.lane_x[4]]           # never took the short flip


def test_a_surveyor_never_closes_into_a_lane_a_heard_neighbour_flies():
    from mission.agents.sortie import SortieSurveyor
    sv = SortieSurveyor.__new__(SortieSurveyor)
    sv.name, sv.plan, sv.mcfg, sv.index, sv.t0 = SURV[7], PLAN, CFG["mission"], 7, 990.0
    sv.table, sv.lost, sv.relay_names = NeighbourTable(1.0), set(), dict(RELAYS)
    for i in range(9):
        if i != 7:
            hear(sv.table, SURV[i], "sweeping", 999.9, role="surveyor", slot=i, x=PLAN.lane_x[i])
    for k in range(4):
        hear(sv.table, RELAYS[k], "on_station", 999.9, slot=k)
    assert sv.lane_rank(1000.0) == 7
    hear(sv.table, SURV[3], "sweeping", 996.0, role="surveyor", slot=3, x=PLAN.lane_x[3])   # S3 silent 4 s
    sv.lost.add(SURV[3])                                           # and confirmed LOST (problem 12)
    assert sv.lane_rank(1000.0) == 7                               # S6 still flies lane 6: stay
    hear(sv.table, SURV[6], "sweeping", 999.9, role="surveyor", slot=6, x=PLAN.lane_x[5] + 2.0)  # S6 closed up
    assert sv.lane_rank(1000.0) == 6                               # now lane 6 is free


def test_a_drone_repairs_its_lost_list_from_the_versioned_list_in_heartbeats():
    from mission.agents.sortie import SortieSurveyor as SS
    sv = SS.__new__(SS)
    sv.name, sv.k, sv.t0, sv.stop_after, sv.extra = SURV[5], 2, None, None, {}
    sv.lost = {SURV[2], SURV[7]}                                   # missed two FOUNDs
    sv.table = NeighbourTable(1.0)
    sv.clock = Clock()
    sv.clock.t = 1000.0
    sv.log = types.SimpleNamespace(event=lambda *a, **k: None)
    hear(sv.table, SURV[4], "on_station", 999.9, role="surveyor", slot=4)
    sv.table.get(SURV[4]).extra["lost"] = [7, [SURV[7]]]           # passed on by a neighbour
    sv.gossip_commands()
    assert sv.lost == {SURV[7]} and sv.lost_version == 7 and sv.extra["lost"] == [7, [SURV[7]]]
    sv.table.get(SURV[4]).extra["lost"] = [5, [SURV[1]]]           # an OLDER list: ignored
    sv.gossip_commands()
    assert sv.lost == {SURV[7]}


def test_losing_an_earlier_launch_group_never_skips_the_current_one():
    g = gcs_stub()
    a, b, c, d, e = SURV[2], SURV[3], SURV[6], SURV[7], SURV[8]
    g.groups, g._group_i, g.k, g.phase = [[a, b], [c, d], [e]], 1, 2, "launch"
    g.home_pad = {n: tuple(PLAN.home_pads.get(n, (0.0, 0.0))) for n in (a, b, c, d, e)}
    g.pad_of = lambda n: (-374.0, -9.0)
    for n in (a, b):
        hear(g.table, n, "outbound", 999.9, role="surveyor", z=45.0)
    for n in (c, d):
        hear(g.table, n, "taking_off", 999.9, role="surveyor", x=-374.0, y=-9.0, z=3.0)
    hear(g.table, e, "ready", 999.9, role="surveyor", x=-374.0, y=-15.0, z=0.2)
    g.st = lambda n: g.table.get(n).state
    granted = []
    g.grant = lambda what, names, now, **k: granted.append(list(names))
    g.log = types.SimpleNamespace(event=lambda *a_, **k_: None)
    g.lost = {a: 999.0, b: 999.0}                                  # the whole earlier group lost
    g.phase_launch(1000.0)
    assert granted == [] and g._group_i == 1                       # still waiting for c, d to clear


def test_a_neighbour_announcing_a_lane_west_frees_its_lane_at_once():
    from mission.agents.sortie import SortieSurveyor
    sv = SortieSurveyor.__new__(SortieSurveyor)
    sv.name, sv.plan, sv.mcfg, sv.index, sv.t0 = SURV[7], PLAN, CFG["mission"], 7, 990.0
    sv.table, sv.lost, sv.relay_names = NeighbourTable(1.0), set(), dict(RELAYS)
    for i in range(9):
        if i != 7:
            hear(sv.table, SURV[i], "sweeping", 999.9, role="surveyor", slot=i, x=PLAN.lane_x[i])
            sv.table.get(SURV[i]).extra["lane"] = i
    for k in range(4):
        hear(sv.table, RELAYS[k], "on_station", 999.9, slot=k)
    hear(sv.table, SURV[4], "sweeping", 996.0, role="surveyor", slot=4, x=PLAN.lane_x[4])     # S4 silent 4 s
    sv.lost.add(SURV[4])                                           # and confirmed LOST (problem 12)
    assert sv.lane_rank(1000.0) == 7                               # S6 still announces lane 6
    sv.table.get(SURV[6]).extra["lane"] = 5                        # S6 closes up (still at x of lane 6)
    sv.table.get(SURV[5]).extra["lane"] = 4
    assert sv.lane_rank(1000.0) == 6                               # we may follow at once (decision 83)


def test_a_drone_giving_way_to_us_is_kept_r_safe_plus_1_m_not_the_full_margin():
    """Decision 89 (node dry run seed 3): relay 3 (right of way) at rest, relay 2 giving way
    26.1 m behind it, relay 3 (waiting at its gate) drifting toward it. With the full hold margin
    (R_SAFE + 3 m) relay 3 held for ever; a yielding drone holds still, so R_SAFE + 1 m is kept."""
    from mission.agents.sortie import SortieRelay
    r = SortieRelay.__new__(SortieRelay)
    r.name, r.plan, r.mcfg, r.cfg, r.params, r.fcfg = RELAYS[3], PLAN, CFG["mission"], CFG, PARAMS, CFG["fleet"]
    r.table, r.lost, r.replaced = NeighbourTable(1.0), set(), {}
    r.clock = Clock()
    r.clock.t = 1000.0
    r.extra, r._hold, r.holds, r.state = {}, None, 0, "to_pad"
    r.log = types.SimpleNamespace(event=lambda *a, **k: None)
    r.drone = types.SimpleNamespace(telemetry=lambda: types.SimpleNamespace(
        x=-326.1, y=5.7, z=45.0, vx=0.0, vy=0.0, vz=0.0, speed=0.0))
    r.own_position = lambda: (-326.1, 5.7, 45.0)
    r.own_velocity = lambda: (0.0, 0.0, 0.0)
    r.trickle_rank = lambda n: 0 if n == RELAYS[3] else 1
    intent = (2.0, 0.0, 0.0)                                       # station-keeping drift toward it
    hear(r.table, RELAYS[2], "to_pad", 999.95, slot=2, x=-301.6, y=5.7, z=45.0)        # 24.5 m, not yielding
    assert r.guard(intent)
    r._hold = None
    hear(r.table, RELAYS[2], "giving_way", 999.95, slot=2, x=-301.6, y=5.7, z=45.0)
    r.table.get(RELAYS[2]).extra["yield_to"] = RELAYS[3]
    assert not r.guard(intent)                                     # may move on
    hear(r.table, RELAYS[2], "giving_way", 999.95, slot=2, x=-304.1, y=5.7, z=45.0)    # 22 m: R_SAFE + 1 m
    r.table.get(RELAYS[2]).extra["yield_to"] = RELAYS[3]                               # + braking still holds
    assert r.guard(intent)


def test_after_suspect_fall_s_a_suspected_relay_is_kept_clear_of_at_its_schedule_place():
    """Decision 90 (node dry run seed 14): after suspect_fall_s of silence the survivors keep
    clear of the place the suspected relay would fly if alive (its schedule place for the count
    it announced), not of its last heard position, which the line has left behind."""
    r = relay(2)
    r.clock.t = 1000.0
    for k in (0, 1):
        hear(r.table, RELAYS[k], "on_station", 999.95, slot=k)
    for i in range(9):
        hear(r.table, SURV[i], "sweeping", 999.95, role="surveyor", slot=i)
    end = r.line_end(1000.0)
    p3 = PLAN.relay_geo.point(end, 3, 4)                        # where a live relay 3 flies now
    hear(r.table, RELAYS[3], "on_station", 998.5, slot=3, x=p3[0], y=p3[1])     # silent 1.5 s, there
    r.table.get(RELAYS[3]).extra["chain_n"] = 4
    there = r.relay_target(1000.0)[0]
    old = PLAN.relay_geo.point(r.line_end(990.0), 3, 4)            # last heard 10 s ago, far behind
    fall = CFG["mission"]["suspect_fall_s"]
    hear(r.table, RELAYS[3], "on_station", 1000.0 - fall - 0.5, slot=3, x=old[0], y=old[1])
    r.table.get(RELAYS[3]).extra["chain_n"] = 4
    assert math.dist(r.relay_target(1000.0)[0][:2], there[:2]) < 0.5
    hear(r.table, RELAYS[3], "on_station", 1000.0 - fall + 0.5, slot=3, x=old[0], y=old[1])   # not yet
    r.table.get(RELAYS[3]).extra["chain_n"] = 4
    assert math.dist(r.relay_target(1000.0)[0][:2], there[:2]) > 1.0


def test_after_suspect_fall_s_the_safety_hold_sees_a_silent_relay_at_its_schedule_place():
    """Decision 94 (node dry runs, relay 2 killed at a turn, seeds 505/506/608): the safety hold
    used the dead relay's LAST heard position until the GCS confirmed it lost, and held the
    relay re-spacing past it 45 m short of that spot. After suspect_fall_s of silence the hold
    now sees it where the re-spacing keeps clear of it (decision 90), moving on with the line;
    before that, and for surveyors, the old rule (last position, dead-reckoned) stays."""
    r = relay(3)
    r.clock.t = 1000.0
    for k in (0, 1):
        hear(r.table, RELAYS[k], "on_station", 999.95, slot=k)
    for i in range(9):
        hear(r.table, SURV[i], "sweeping", 999.95, role="surveyor", slot=i)
    fall = CFG["mission"]["suspect_fall_s"]
    old = (-236.3, 96.9)                                           # where it was last heard
    sched = PLAN.relay_geo.point(r.line_end(1000.0), 2, 4)         # where it would fly now
    assert math.dist(old, sched[:2]) > 30.0
    # silent longer than suspect_fall_s: seen at its schedule place, with the place's velocity
    hear(r.table, RELAYS[2], "on_station", 1000.0 - fall - 0.5, slot=2, x=old[0], y=old[1])
    r.table.get(RELAYS[2]).extra["chain_n"] = 4
    o = r.others(1000.0, False)[RELAYS[2]]
    assert math.dist(o[:2], sched[:2]) < 0.5 and o[2] == pytest.approx(20.0)
    # silent less than suspect_fall_s (but past dead_reckon_max_s): its last position, as before
    hear(r.table, RELAYS[2], "on_station", 1000.0 - fall + 0.5, slot=2, x=old[0], y=old[1])
    r.table.get(RELAYS[2]).extra["chain_n"] = 4
    assert math.dist(r.others(1000.0, False)[RELAYS[2]][:2], old) < 0.5
    # the relay count it announced is not the full chain: its place is unknown, last position
    hear(r.table, RELAYS[2], "on_station", 1000.0 - fall - 0.5, slot=2, x=old[0], y=old[1])
    r.table.get(RELAYS[2]).extra["chain_n"] = 3
    assert math.dist(r.others(1000.0, False)[RELAYS[2]][:2], old) < 0.5
    # a surveyor keeps the old rule
    s = SortieMixin.silent_relay_place(r, RELAYS[2], r.table.get(RELAYS[2]), 1000.0)
    assert s is None
