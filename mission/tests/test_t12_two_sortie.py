"""T12 (Dev 2): the 1 km two-sortie mission's plan.

* D76 / T12 Review 2 item 1: the planner refuses a two-sortie plan above fleet.max_drones (24).
* The plan at the configured heights fits that limit and its own timeline (no problems).
"""
import pytest

from mission.mission_plan import plan_mission
from mission.planner import PlanError
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import MANIFEST_1KM, kit_manifest

PARAMS = load_params("test/params.yaml")


def _cfg():
    cfg = load_config(manifest=MANIFEST_1KM)      # the 1 km world, the mission's own config
    cfg["mission"]["mode"] = "two_sortie"
    return cfg


def test_two_sortie_plan_fits_24_drones_and_its_timeline():
    cfg = _cfg()
    plan = plan_mission(cfg, PARAMS, kit_manifest(24, base=MANIFEST_1KM))
    n = plan.info["flying"] + len(plan.info["spares"])
    assert n <= cfg["fleet"]["max_drones"]["two_sortie"] == 24
    assert plan.info["two_sortie_problems"] == []


def test_planner_refuses_a_two_sortie_plan_above_max_drones():
    cfg = _cfg()
    cfg["fleet"]["max_drones"]["two_sortie"] = 17          # the plan needs 18 (11 + 6 + 1 spare)
    cfg["mission"]["degrade"] = False                       # refusal is the non-degrading planner's answer
    with pytest.raises(PlanError, match="max_drones"):
        plan_mission(cfg, PARAMS, kit_manifest(24, base=MANIFEST_1KM))


def test_degrading_planner_never_plans_above_max_drones():
    """D76 + T12 Review 5 item 2: above the limit the planner flies the most that fit (fewer lanes),
    never more drones than the limit, and says what is lost."""
    cfg = _cfg()
    cfg["fleet"]["max_drones"]["two_sortie"] = 17
    plan = plan_mission(cfg, PARAMS, kit_manifest(24, base=MANIFEST_1KM))
    assert len(plan.roles) + len(plan.spares) <= 17
    assert plan.info.get("degraded_lost") and "not swept" in plan.sorties["timeline"]["choice"]


def _degraded(params):
    cfg = _cfg()
    plan = plan_mission(cfg, params, kit_manifest(24, base=MANIFEST_1KM))
    tl = plan.sorties["timeline"]
    return cfg, plan, tl


def test_r_comm_75_degrades_instead_of_refusing_and_says_what_is_lost():
    """T12 Review 5 item 2 (owner): degrade, don't refuse. R_COMM 75 does not fit 11 lanes in the 24 pads'
    timeline; the plan flies fewer lanes, within the fleet limit, and says which strip is not swept."""
    cfg, plan, tl = _degraded(dict(PARAMS, R_COMM=75))
    assert plan.info["two_sortie_problems"] == []
    assert plan.info["flying"] + len(plan.info["spares"]) <= cfg["fleet"]["max_drones"]["two_sortie"]
    assert plan.info["surveyors"] < 14 and plan.info.get("degraded_lost")
    assert "not swept" in tl["choice"] and "PLAN:" in plan.info["timeline_text"]


def test_t_max_15_degrades_instead_of_refusing():
    cfg, plan, tl = _degraded(dict(PARAMS, T_MAX_BATTERY=15))
    assert plan.info["two_sortie_problems"] == []
    assert plan.info.get("degraded_lost") and plan.info["surveyors"] < 11
    one = tl.get("one")
    end = (tl["s2"]["sweep_until_abs_limit"] if tl["mode"] == "two_sortie" else one["sweep_until_abs"])
    assert end >= tl["s2"]["need_until_abs"] - 1e-6     # the remaining lanes ARE swept after the last marker


def test_gateways_variant_plans_two_fixed_gateways_and_a_link_within_the_limit():
    """T12 Review 2 item 3: Stage 1's two gateways + link (mission/gateways.py) as a plan variant."""
    import math
    cfg = _cfg()
    cfg["mission"]["relays"] = "gateways"
    cfg["mission"]["refuse_bad_plan"] = False        # (its timeline is checked by the planner; T12-19)
    plan = plan_mission(cfg, PARAMS, kit_manifest(24, base=MANIFEST_1KM))
    geo = plan.relay_geo
    assert plan.info["relays"] == 7 and plan.info["flying"] + len(plan.info["spares"]) <= 24
    hop = cfg["planner"]["spacing_margin"] * PARAMS["R_COMM"]
    for y in (-plan.y_turn, -30.0, 0.0, 30.0, plan.y_turn):
        end = (plan.x_near, y)
        pts = geo.points(end, geo.n)
        assert pts[:2] == geo.gw                                     # the gateways never move
        assert max(geo.hops(end, geo.n)) <= hop + 1e-6
        assert min(math.dist(p, q) for i, p in enumerate(pts) for q in pts[i + 1:]) >= PARAMS["R_SAFE"] + 4 - 1e-6


def test_stacked_climb_target_comes_down_from_an_overshoot():
    """T12-25 (Dev 3's real-simulator stall, run two1_s1 on d567fedb): the drone overshot its 26 m top
    to ~29 m during a hold, the hold reset the target to the drone's own height (27 m), and the old step
    only followed the drone down at ~1 mm/s for 510 s. The target must reach the top within a few
    seconds by itself, whatever the drone does."""
    from mission.agents.sortie import stack_target_step
    zt, w, t = 27.0, 0.0, 0.0
    while zt > 26.0 + 1e-9 and t < 30.0:
        zt, w = stack_target_step(zt, w, 26.0, 5.0, 2.0, 0.2)
        t += 0.2
    assert zt == 26.0 and t <= 1.0


def test_stacked_climb_target_climbs_with_a_planned_slow_down_and_stops_at_the_ceiling():
    from mission.agents.sortie import stack_target_step
    zt, w, t, peak_w = 6.0, 0.0, 0.0, 0.0
    while t < 60.0:
        zt, w = stack_target_step(zt, w, 74.0, 5.0, 2.0, 0.2)
        peak_w = max(peak_w, w)
        t += 0.2
        assert zt <= 74.0 + 1e-9
    assert zt == 74.0 and w == 0.0 and peak_w <= 5.0 + 1e-9


def test_a_follower_stops_before_its_predecessors_pad_leg():
    """T12-35, the case seen (failure set c01, cc94b49f seed 1): relay 16 holds at (-540, -41, 74) for
    the leg to its pad (-618, 3); relay 12, after it in the landing order, crept to (-562, -46, 74),
    15.5 m from that leg, and both waited 3,100 s. Now 12 stops before the corridor (27 + 3 m)."""
    from mission.agents.sortie import SortieMixin as A
    a, b, need = (-540.0, -41.0), (-618.0, 3.0), 27.0
    assert A.leg_blocked_by(a, b, 74.0, (-562.3, -46.1, 74.0), need)          # where 12 stood: blocks 16
    # 12 coming from (-568, -67) towards the hold point: capped to a stop short of the corridor
    me, ahead = (-568.0, -67.0, 74.0), (-565.0, -63.0, 74.0)
    d = A.leg_dist(a, b, 74.0, me)
    assert d > need + 3.0
    cap = A.leg_keepout_cap(me, ahead, a, b, 74.0, need, 2.5)
    assert abs(cap - (2 * 2.5 * (d - need - 3.0)) ** 0.5) < 1e-6
    inside = (-560.0, -45.0, 74.0)
    assert A.leg_keepout_cap(inside, (-558.0, -42.0, 74.0), a, b, 74.0, need, 2.5) == 0.0   # no further in
    assert A.leg_keepout_cap(inside, (-563.0, -49.0, 74.0), a, b, 74.0, need, 2.5) == float("inf")  # may leave


def test_the_recall_freezes_the_relays_counted_in_the_last_seconds_not_one_instant():
    """T12-37, the case seen (failure set c02, cc94b49f seed 1): relay key 3 killed at the turn, the
    same second as the RECALL; for a moment the others counted only 2-3 relays and that count froze:
    the chain stayed 120 m short of the line. Now the frozen set holds every relay counted in the
    window; suspicion then removes only the dead one (5 of 6)."""
    from mission.agents.sortie import SortieRelay
    hist = [(444.0, frozenset({0, 1, 2, 3, 4, 5})), (450.0, frozenset({0, 1, 2, 3, 4, 5})),
            (453.5, frozenset({0, 1, 4}))]
    frozen = SortieRelay.recall_freeze({0, 1}, hist)
    assert frozen == {0, 1, 2, 3, 4, 5}
    counted_now = {0, 1, 2, 4, 5}                    # key 3 suspected (silent): it drops out
    assert sorted(k for k in counted_now if k in frozen) == [0, 1, 2, 4, 5]
    assert 9 not in SortieRelay.recall_freeze({0, 1}, hist)   # a spare arriving later is still not counted


def test_a_later_drone_behind_the_leg_start_does_not_block_it():
    """T12-38, the case seen (R_COMM 75 seed 1, 1584da75): relay 12 holds at (-542.4, -42.9, 74) for its
    leg to its pad (-618, 3); surveyor 3, after it in the landing order, stopped behind it at
    (-545.0, -69.6, 74), 26.8 m away (clearance 27 m). Flying the leg only takes 12 away from it."""
    from mission.agents.sortie import SortieMixin as A
    a, b, o, need = (-542.4, -42.9), (-618.0, 3.0), (-545.0, -69.6, 74.0), 27.0
    assert A.leg_blocked_by(a, b, 74.0, o, need)                                  # the old rule: blocked
    assert not A.leg_blocked_by(a, b, 74.0, o, need, behind_ok=True, r_safe=21.0)
    # ... but not an EARLIER drone there, nor a later one closer than R_SAFE + 1, nor one beside the leg
    assert A.leg_blocked_by(a, b, 74.0, (-545.0, -58.0, 74.0), need, behind_ok=True, r_safe=21.0)
    assert A.leg_blocked_by(a, b, 74.0, (-562.3, -46.1 + 25.0, 74.0), need, behind_ok=True, r_safe=21.0)
    # along the leg, the distance to that drone only grows
    import math
    d = [math.dist(o, (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), 74.0)) for t in (0, .1, .3, .6, 1)]
    assert d == sorted(d)


def test_the_keep_out_holds_while_the_leader_flies_its_pad_leg():
    """T12-39, the case seen (failure set c02 seed 1, 7489a3b1): relay 16 flies its leg to its pad while
    relay 12 (after it) flies on along its route towards the leg: 12 is capped to a stop short of it."""
    import inspect
    from mission.agents.sortie import SortieMixin as A
    assert '"pad_approach"' in inspect.getsource(A.follow_cap)          # the keep-out covers the leg flight
    leader, pad, need = (-570.0, -20.0), (-618.0, 3.0), 27.0                # 16 part-way along its leg
    me, ahead = (-560.0, -62.0, 74.0), (-561.0, -57.0, 74.0)                # 12 heading north towards it
    d = A.leg_dist(leader, pad, 74.0, me)
    assert d > need + 3.0
    cap = A.leg_keepout_cap(me, ahead, leader, pad, 74.0, need, 2.5)
    assert cap < 14.0 and abs(cap - (2 * 2.5 * (d - need - 3.0)) ** 0.5) < 1e-6


def test_a_waiting_relay_counts_a_stable_chain():
    """T12-37c, the case seen (R_COMM 75 batch on e7188515's code, seed 2): while waiting for GO HOME
    the relays' counts flapped 8-5-7 (momentary suspicion near the radio limit), two relays took the
    same rank and closed to 17.8 m. Now: the RECALL's frozen set minus only GCS-confirmed LOST relays."""
    from types import SimpleNamespace
    from mission.agents.sortie import SortieRelay
    names = {k: f"r{k}" for k in range(8)}
    heard = {f"r{k}": SimpleNamespace(t=500.0) for k in range(8)}
    heard["r1"].t = 497.5                                   # 2.5 s quiet: near the radio limit, still counted
    heard["r6"].t = 490.0                                   # 10 s silent (T12-37d): dead, though nobody told us
    me = SimpleNamespace(index=4, relay_names=names, _stable_count=True, _recall_keys=set(range(8)),
                         t0=100.0, stop_after=400.0, lost={"r3"}, mcfg={"stable_silent_s": 5.0},
                         table=heard, silent_for=lambda e, now: now - e.t,
                         gone=lambda n, now: n == "r3")          # r3: LOST and silent
    assert SortieRelay.counted_relays(me, 500.0) == [0, 1, 2, 4, 5, 7]


def test_a_surveyor_does_not_outrun_its_west_neighbour_still_taking_off():
    """T12-41, the case seen (Dev 3, 2ccb5d9a seed 6, sortie 2 launch): surveyor 1 outbound at
    (-348, 6, 74) while surveyor 0, its radio link back, still took off over its pad on the same side."""
    from mission.agents.sortie import SortieMixin as A
    assert A.leash_applies("taking_off", 3.0, 6.0)            # same side, still climbing: leashed (new)
    assert not A.leash_applies("outbound", 3.0, 6.0)          # same side, flying out: free (T12-7, no chaining)
    assert A.leash_applies("outbound", -40.0, 6.0)            # other side: leashed (T12-7)
    assert not A.leash_applies("sweeping", -40.0, 6.0)


def test_frame_delivery_lag_is_not_taken_as_the_camera_clock_offset():
    """T13-2 (camera run B, 8d011810, seed 613): frames arrived ~2.5 sim s late; the median offset
    became -2.5 s and sortie 2's reports were 24-25 m ahead along a 9.5 m/s sweep."""
    from mission.detect import camera_clock_offset
    from mission.settings import load_config
    cap = load_config()["detect"]["clock_offset_max_s"]
    assert camera_clock_offset([0.06] * 50, cap) == 0.06              # T4's real offset stays
    lagged = [-2.5 + 0.01 * i for i in range(50)]                        # B: delivery lag
    off = camera_clock_offset(lagged, cap)
    assert abs(off) <= cap
    assert abs(off) * 9.5 < 3.0                                          # error at B's sweep speed
    assert camera_clock_offset([], cap) == 0.0
