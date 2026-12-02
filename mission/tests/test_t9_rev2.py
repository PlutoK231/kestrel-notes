"""T9 Rev 2 (D55, D56): the V corridor and the changes built on it."""
import copy
import math

import pytest

from mission.safety import corridor_shape, fence_from_config, fence_polygon
from mission.settings import load_config


def _cfg(mode):
    c = copy.deepcopy(load_config())
    c["mission"]["mode"] = mode
    return c


def test_two_sortie_keeps_the_strip():
    c = _cfg("two_sortie")
    assert corridor_shape(c) == "strip"
    assert fence_polygon(c) == [tuple(map(float, p)) for p in c["geofence"]["polygon"]]


def test_inflight_uses_the_v():
    c = _cfg("inflight")
    assert corridor_shape(c) == "v"
    f = fence_from_config(c)
    assert f.inside(-370, 20.5, 0) and not f.inside(-370, 22, 0)        # +-21 m from -380 to -365
    assert f.inside(-251, 79, 0) and not f.inside(-251, 81, 0)          # +-80 m at the forest edge
    assert f.inside(-307.5, 50, 0) and not f.inside(-307.5, 52, 0)      # halfway: +-50.5 m
    assert f.inside(0, 249, 0) and not f.inside(0, 251, 0)              # the forest is unchanged


def test_shape_can_be_forced():
    c = _cfg("inflight")
    c["geofence"]["corridor_shape"] = "strip"
    assert corridor_shape(c) == "strip"
    c["geofence"]["v"]["edge_half_width_m"] = 100
    c["geofence"]["corridor_shape"] = "v"
    assert fence_from_config(c).inside(-251, 99, 0)


# ---------------------------------------------------------------------------------------------
# T9-58: the in-flight mission's transit layers (47 / 74 m) - two-sortie keeps 45 / 70
# ---------------------------------------------------------------------------------------------
def test_inflight_layers_are_r_safe_plus_6_apart():
    from mission.settings import load_params
    from mission.swaps import apply_inflight_layers
    c = apply_inflight_layers(_cfg("inflight"))
    r_safe = load_params(c["params_file"])["R_SAFE"]
    margin = c["swaps"]["sep_margin_m"]
    out, back, work = c["transit_out_alt_m"], c["transit_back_alt_m"], c["survey_alt_m"]
    assert out - work >= r_safe + margin and back - out >= r_safe + margin
    assert back <= c["geofence"]["z_max"] - 5.0
    assert c["mission"]["recall_alt_m"] == out and c["mission"]["gate_wait_alt_m"] == back
    t = apply_inflight_layers(_cfg("two_sortie"))
    assert (t["transit_out_alt_m"], t["transit_back_alt_m"]) == (45, 70)


# ---------------------------------------------------------------------------------------------
# Review 2 item 1: the relay handover BESIDE (no 5th relay)
# ---------------------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def planner_v():
    """A SwapPlanner for the Rev 2 design: the V corridor, layers 47 / 74, beside relays."""
    from mission.mission_plan import _kit_grid, plan_mission
    from mission.settings import load_params
    from mission.swap_plan import SwapPlanner
    from mission.swaps import apply_inflight_layers
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = apply_inflight_layers(_cfg("inflight"))
    params = load_params(cfg["params_file"])
    man = kit_manifest(24)
    plan = plan_mission(cfg, params, man)
    tl = plan.sorties["timeline"]
    takeoff = {n: t for n, t in tl["s1"]["takeoff_rel"].items()}
    roster = {"surveyor": {}, "relay": {}}
    for n, (k, i) in plan.roles.items():
        roster[k][i] = n
    end_t = cfg["mission"]["last_marker_s"] + tl["cycle_s"]
    sp = SwapPlanner(plan, cfg, params, roster, takeoff, {}, tl["s1"]["start_rel"], end_t, _kit_grid(man),
                     busy_until=max(takeoff.values()) + 30.0, failure_spares=[])
    return sp, plan


def test_beside_relay_handover_never_inserts_a_fifth_relay(planner_v):
    sp, plan = planner_v
    assert sp.sc.relay_beside
    H = sp.t0 + 2 * sp.pass_s
    tr, info = sp.spare_relay_track("S", 1, (-362.0, 15.0), H - 150.0, H, sp.sc.relay_side_m)
    g = sp.grid
    # at the duty change the spare is relay_side_m from the place, at the work height
    i_h = g.i(H) - tr.i0
    place = sp.relay_place(g.i(H), 1)
    assert abs(math.dist(tr.xyz[i_h][:2], place) - sp.sc.relay_side_m) < 1.0
    assert abs(tr.xyz[i_h][2] - sp.sc.alt) < 0.5
    # the slide starts only once the old relay is above relay_slide_after_z_m, and ends on the place
    assert info["slide_t"] >= H + (sp.sc.relay_slide_z - sp.sc.alt) / sp.sc.climb - 1e-6
    assert math.dist(tr.xyz[-1][:2], sp.relay_place(tr.i1 - 1, 1)) < 1.5


def test_beside_spare_and_old_relay_keep_r_safe_plus_margin(planner_v):
    sp, plan = planner_v
    sc = sp.sc
    # a moment with the line near the middle (the chain straight along the corridor)
    import numpy as np
    i_mid = int(np.argmin(np.abs(sp.ly[sp.grid.i(sp.t0 + 60):sp.grid.i(sp.t0 + 200)]))) + sp.grid.i(sp.t0 + 60)
    H = sp.grid.t(i_mid)
    for side in (sc.relay_side_m, -sc.relay_side_m):
        tr, info = sp.spare_relay_track("S", 1, (-362.0, 15.0), H - 150.0, H, side)
        ttr, tinfo = sp.tired_relay_track("T", 1, H, (-374.0, -15.0), info["leave_t"])
        a, b = max(tr.i0, ttr.i0), min(tr.i1, ttr.i1)
        d = np.linalg.norm(tr.xyz[a - tr.i0:b - tr.i0] - ttr.xyz[a - ttr.i0:b - ttr.i0], axis=1)
        assert d.min() >= sc.r_safe + sc.margin_m - 0.5, (side, d.min())


def test_relay_side_point_is_across_the_chain(planner_v):
    sp, plan = planner_v
    i = sp.grid.i(sp.t0)                             # at START the line is at y = 0: the chain is straight
    p = sp.relay_place(i, 1)
    s = sp.relay_side_xy(i, 1, 1.0)
    assert abs(math.dist(p, s) - sp.sc.relay_side_m) < 1e-6
    assert abs(s[0] - p[0]) < 3.0                    # straight chain along x: the side is in y


# ---------------------------------------------------------------------------------------------
# Rev 2 section 2: rides home fan out in the V (no single mouth point)
# ---------------------------------------------------------------------------------------------
def test_home_rides_end_across_the_v_not_at_one_point(planner_v):
    sp, plan = planner_v
    ys = set()
    for k in range(0, 100, 7):
        H = sp.t0 + 2 * sp.pass_s + k
        tr, info = sp.tired_surveyor_track("x", 4, H, (-374.0, 15.0))
        # where it crosses x = exit_x (the corridor point) at the home layer
        for x, y, z in tr.xyz:
            if x <= sp.sc.exit_x + 0.5 and z > sp.sc.back_alt - 1.0:
                ys.add(round(y))
                break
    assert max(ys) - min(ys) > 2 * sp.sc.exit_y + 10.0, ys          # wider than the old +-12 m mouth
    assert all(abs(y) <= sp.sc.home_exit_y + 1.0 for y in ys)


# ---------------------------------------------------------------------------------------------
# Review 2, dry run 61: a queued drone never flies back toward its hold point
# ---------------------------------------------------------------------------------------------
def test_queue_hold_point_never_behind_us():
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    me = SimpleNamespace(drone=SimpleNamespace(telemetry=lambda: SimpleNamespace(x=-240.0, y=118.0)))
    # we started waiting at (-240, 100) heading north (+y) and braked 18 m past it
    assert SwapDrone.hold_point(me, -240.0, 100.0, (0.0, 1.0)) == (-240.0, 118.0)
    # not yet past it: hold it
    me2 = SimpleNamespace(drone=SimpleNamespace(telemetry=lambda: SimpleNamespace(x=-240.0, y=95.0)))
    assert SwapDrone.hold_point(me2, -240.0, 100.0, (0.0, 1.0)) == (-240.0, 100.0)


# ---------------------------------------------------------------------------------------------
# T9-68: the first round can relieve the east-most lanes first
# ---------------------------------------------------------------------------------------------
def test_round1_far_first_moves_east_lanes_to_the_front(planner_v):
    sp, plan = planner_v
    lanes = sorted(plan.lane_x, key=lambda i: plan.lane_x[i])          # west -> east
    r1 = [("relay", 0)] + [("surveyor", i) for i in lanes] + [("relay", 1)]
    assert sp.round1_order(r1, 0) == r1                                 # 0: unchanged
    out = sp.round1_order(r1, 2)
    assert set(out[:2]) == {("surveyor", lanes[-1]), ("surveyor", lanes[-2])}
    assert out[:2] == [q for q in r1 if q in out[:2]]                   # urgency order kept among them
    assert out[2:] == [q for q in r1 if q not in out[:2]]               # the rest keep their order
    assert sorted(out) == sorted(r1)                                    # nobody lost or doubled


# ---------------------------------------------------------------------------------------------
# T9-69: round 1 may undo the previous handover and re-time it (bounded backtracking)
# ---------------------------------------------------------------------------------------------
def _round1_with_fakes(sp, monkeypatch, backtracks):
    """Run schedule() with a fake try_job / _commit: the LAST first-round position fits only if
    the position committed just before it has moved >= 15 s from the time it got first (as when
    lane 8's spare clashed with the previous job's flights). Returns (problems, jobs, n)."""
    class New:                               # (a fake job / drone name: hashable, unlike SimpleNamespace)
        def __init__(self, handover_t, num, pos):
            self.handover_t, self.num, self.pos = handover_t, num, pos

    first_h, order, state = {}, [], {}

    def committed():
        return {q: n.handover_t for q, n in state["holder"].items() if isinstance(n, New)}

    def fake_try(p, H, tired, *a):
        c = committed()
        if len(c) == state["n"] - 1 and p not in c:
            prev = max(c, key=order.index)
            if abs(c[prev] - first_h[prev]) < 15.0:
                sp._why = "fake clash"
                return None
        return {"H": H}

    def fake_commit(ok, p, num, holder, t_off, deadline, pool, occ, tracks, windows, skips, ops, jobs, log):
        state["holder"] = holder
        new = New(ok["H"], num, p)
        holder[p] = new
        t_off[new] = 1e9                     # (never needs another relief: the main loop ends)
        first_h.setdefault(p, ok["H"])
        if p not in order:
            order.append(p)
        jobs.append(new)
        return ok["H"]

    monkeypatch.setattr(sp, "try_job", fake_try)
    monkeypatch.setattr(sp, "_commit", fake_commit)
    monkeypatch.setattr(sp.sc, "round1_backtracks", backtracks)
    monkeypatch.setattr(sp.sc, "round1_far_first", 0)
    state["holder"] = {}
    need = sp.end_need()
    state["n"] = sum(1 for q, v in need.items() if sp.takeoff[sp.roster[q[0]][q[1]]] + sp.sc.cap_s < v)
    jobs, problems = sp.schedule(45.0, {}, seed=0)
    return problems, jobs, state["n"]


def test_round1_backtracking_off_gives_up_as_before(planner_v, monkeypatch):
    sp, _plan = planner_v
    problems, jobs, n = _round1_with_fakes(sp, monkeypatch, 0)
    assert n >= 3
    assert problems and "no first-round handover" in problems[0]
    assert len(jobs) == n - 1 and sp.backtracks == 0


def test_round1_backtracking_re_times_the_previous_handover(planner_v, monkeypatch):
    sp, _plan = planner_v
    problems, jobs, n = _round1_with_fakes(sp, monkeypatch, 3)
    assert problems == []
    assert len(jobs) == n                                   # every position once, nobody doubled
    assert len({j.pos for j in jobs}) == n
    assert sp.backtracks == 1
    hs = sorted(j.handover_t for j in jobs)
    assert all(b - a >= sp.sc.min_gap_s - 1e-9 for a, b in zip(hs, hs[1:]))   # the gap rule still holds


# ---------------------------------------------------------------------------------------------
# T9-70: a position about to go late may be handed over EARLIER than the forward walk tried
# ---------------------------------------------------------------------------------------------
def _rescue_with_fakes(sp, monkeypatch, window):
    """schedule() without the first round and with fakes: the most urgent position fits only
    30 s or more before the first time the forward walk tries it, every other handover fits
    anywhere. Returns (problems, jobs, that position, its deadline, first try)."""
    class New:
        def __init__(self, handover_t, num, pos, kind):
            self.handover_t, self.num, self.pos, self.kind = handover_t, num, pos, kind

    need = sp.end_need()
    dl = {q: sp.deadline(q[0], q[1], sp.takeoff[sp.roster[q[0]][q[1]]]) for q in need}
    target = min(dl, key=dl.get)

    first_try = []

    def fake_try(p, H, tired, pool, occ, ops, tracks, windows, skips, pad_clash, pad_free):
        if p == target and tired == sp.roster[p[0]][p[1]]:
            if not first_try:
                first_try.append(H)
            if H > first_try[0] - 30.0:          # (fits only 30 s before the walk first tried it)
                sp._why = "fake: too late for this lane"
                return None
        return {"H": H}

    def fake_commit(ok, p, num, holder, t_off, deadline, pool, occ, tracks, windows, skips, ops, jobs, log):
        new = New(ok["H"], num, p, p[0])
        holder[p] = new
        t_off[new] = 1e9                     # (never needs another relief)
        jobs.append(new)
        return ok["H"]

    monkeypatch.setattr(sp, "try_job", fake_try)
    monkeypatch.setattr(sp, "_commit", fake_commit)
    monkeypatch.setattr(sp.sc, "round1_even", False)
    monkeypatch.setattr(sp.sc, "rescue_window_s", window)
    jobs, problems = sp.schedule(45.0, {}, seed=0)
    return problems, jobs, target, dl[target], first_try[0]


def test_rescue_off_declares_the_position_late(planner_v, monkeypatch):
    sp, _plan = planner_v
    problems, _jobs, target, _d, _f = _rescue_with_fakes(sp, monkeypatch, 0.0)
    assert problems and "not relieved by its deadline" in problems[0] and f"{target[0]} {target[1]}" in problems[0]


def test_rescue_finds_an_earlier_handover(planner_v, monkeypatch):
    sp, _plan = planner_v
    problems, jobs, target, d, first = _rescue_with_fakes(sp, monkeypatch, 600.0)
    assert problems == []
    assert sp.rescues >= 1
    h = [j.handover_t for j in jobs if j.pos == target]
    assert len(h) == 1 and d - 600.0 - 1e-9 <= h[0] <= first - 30.0
    hs = [j.handover_t for j in jobs]
    assert hs == sorted(hs) and [j.num for j in jobs] == list(range(1, len(jobs) + 1))   # renumbered in time order
    assert all(abs(a - b) >= sp.sc.min_gap_s - 1e-9 for i, a in enumerate(hs) for b in hs[i + 1:])


# ---------------------------------------------------------------------------------------------
# T9-72: several landing choices for the tired drone, each checked for separation
# ---------------------------------------------------------------------------------------------
def _one_build(sp, monkeypatch, n):
    monkeypatch.setattr(sp.sc, "land_options", n)
    lane = sorted(sp.plan.lane_x)[4]
    tired = sp.roster["surveyor"][lane]
    sp._tired_off = sp.takeoff[tired]
    pad = tuple(sorted(sp.pads_all)[0])
    H = sp.t0 + 3 * sp.pass_s
    occ = {q: [] for q in sp.pads_all}
    for _k in range(12):                              # (a handover time whose spare can be in place)
        out = sp._build(("surveyor", lane), H, 0.0, "spare_x", tired, pad, -math.inf, occ, [],
                        lambda *a: None, lambda *a: True, sp.side_offsets(lane)[0])
        if out is not None:
            return out
        H += 7.0
    raise AssertionError(sp._why)


def test_land_options_one_is_the_old_single_choice(planner_v, monkeypatch):
    sp, _plan = planner_v
    builds = _one_build(sp, monkeypatch, 1)
    assert len(builds) == 1


def test_land_options_give_distinct_pads_and_share_the_spare_flight(planner_v, monkeypatch):
    sp, _plan = planner_v
    best = _one_build(sp, monkeypatch, 1)[0]
    builds = _one_build(sp, monkeypatch, 4)
    assert len(builds) == 4
    first = builds[0]
    assert first[0].land_pad == best[0].land_pad and first[0].gate_t == best[0].gate_t   # same best choice
    keys = {(b[0].land_pad, round(b[0].info["gate_wait_s"], 3)) for b in builds}
    assert len(keys) == 4                                                   # 4 different (pad, wait)
    assert all(b[0].launch_t == first[0].launch_t and b[0].spare == "spare_x" for b in builds)
    assert all(b[1][0] is first[1][0] for b in builds)                      # one spare flight
    assert all(b[2][1][0] == b[0].land_pad and b[2][1][4] == "landing" for b in builds)
    cap = sp.sc.cap_s - sp.sc.reserve_s
    assert all(b[0].land_t - sp._tired_off <= cap for b in builds)          # every option in time


# ---------------------------------------------------------------------------------------------
# T9-73: the relay beside point may be turned toward the next relay (the V is narrow at the GCS)
# ---------------------------------------------------------------------------------------------
def test_side_offset_vec_square_matches_the_old_formula():
    import numpy as np
    from mission.swaps import side_offset_vec
    u = np.array((0.6, 0.8))
    for sign in (1.0, -1.0):
        v = side_offset_vec(u, sign, 28.0, 0.0)
        assert np.allclose(v, sign * 28.0 * np.array((-0.8, 0.6)))


def test_side_offset_vec_turned_keeps_length_and_leans_to_the_next_relay():
    import numpy as np
    from mission.swaps import side_offset_vec
    u = np.array((1.0, 0.0))
    for sign in (1.0, -1.0):
        v = side_offset_vec(u, sign, 28.0, 60.0)
        assert abs(np.hypot(*v) - 28.0) < 1e-9
        assert v[0] > 0                                  # toward the next relay on both sides
        assert abs(abs(v[1]) - 14.0) < 1e-9              # half as far across: fits a narrow V
        assert np.sign(v[1]) == sign                     # still on the asked side


def test_turned_side_point_in_planner_and_config(planner_v):
    sp, plan = planner_v
    assert sp.sc.relay_side_angles[0] == 0.0             # square first (T9-73: then 35, 60)
    i = sp.grid.i(sp.t0)                                 # straight chain along x at START
    p = sp.relay_place(i, 1)
    s0 = sp.relay_side_xy(i, 1, 1.0)
    s60 = sp.relay_side_xy(i, 1, 1.0, 60.0)
    assert abs(math.dist(p, s60) - sp.sc.relay_side_m) < 1e-6
    assert abs(s60[1] - p[1]) < abs(s0[1] - p[1]) - 10.0   # much less across the corridor
    nxt = sp.relay_place(i, 2)
    assert math.dist(s60, nxt) < math.dist(s0, nxt)        # turned toward the next relay


def test_turned_relay_job_flies_to_the_turned_point_and_verifies(planner_v):
    sp, plan = planner_v
    H = sp.t0 + 2 * sp.pass_s
    tr, info = sp.spare_relay_track("S", 1, (-362.0, 15.0), H - 150.0, H, sp.sc.relay_side_m, 45.0)
    i_h = sp.grid.i(H) - tr.i0
    side = sp.relay_side_xy(sp.grid.i(H), 1, 1.0, 45.0)
    assert math.dist(tr.xyz[i_h][:2], side) < 1.5
    # a saved job without side_deg (older schedule files) still loads as square
    from mission.swap_plan import Job
    j = Job(num=1, kind="relay", pos=1, spare="S", tired="T", pad_from=(0, 0), launch_t=0.0, handover_t=1.0)
    assert j.side_deg == 0.0 and "side_deg" in j.row()


# ---------------------------------------------------------------------------------------------
# T9-74: the old relay may follow its moving place up to the back layer (default off)
# T9-75: the planner's beside spare never flies straight at a side point outside the fence
# ---------------------------------------------------------------------------------------------
def test_old_relay_follow_climb_off_hovers(planner_v, monkeypatch):
    sp, plan = planner_v
    monkeypatch.setattr(sp.sc, "relay_follow_climb", False)
    sp._core_cache.clear()
    H = sp.t0 + 2 * sp.pass_s + 20.0
    leave_t = H + (sp.sc.leave_z - sp.sc.alt) / sp.sc.climb
    ttr, _ = sp.tired_relay_track("T", 3, H, (-374.0, -15.0), leave_t)
    g = sp.grid
    a, b = g.i(leave_t) + 1 - ttr.i0, g.i(H + (sp.sc.back_alt - sp.sc.alt) / sp.sc.climb) - ttr.i0
    xy = ttr.xyz[a:b, :2]
    assert float(abs(xy - xy[0]).max()) < 1e-6         # hovering from the leave height on (as before)
    sp._core_cache.clear()


def test_old_relay_follow_climb_on_tracks_the_place(planner_v, monkeypatch):
    sp, plan = planner_v
    monkeypatch.setattr(sp.sc, "relay_follow_climb", True)
    sp._core_cache.clear()
    g = sp.grid
    for k in range(12):                                  # find a moment the far end of the chain moves
        H = sp.t0 + 2 * sp.pass_s + 9.0 * k
        t_up = H + (sp.sc.back_alt - sp.sc.alt) / sp.sc.climb
        if math.dist(sp.relay_place(g.i(H), 3), sp.relay_place(g.i(t_up), 3)) > 20.0:
            break
    else:
        raise AssertionError("no moving moment found")
    leave_t = H + (sp.sc.leave_z - sp.sc.alt) / sp.sc.climb
    ttr, _ = sp.tired_relay_track("T", 3, H, (-374.0, -15.0), leave_t)
    i_up = g.i(t_up)
    assert math.dist(ttr.xyz[i_up - ttr.i0][:2], sp.relay_place(i_up, 3)) < 1.0
    assert abs(ttr.xyz[i_up - ttr.i0][2] - sp.sc.back_alt) < 1.5
    sp._core_cache.clear()


def test_beside_spare_track_stays_inside_the_fence(planner_v):
    sp, plan = planner_v
    g, fence = sp.grid, plan.fence
    worst = math.inf
    for k in range(16):
        H = sp.t0 + 150.0 + 61.0 * k
        for key in sorted(sp.roster["relay"]):
            for side in (sp.sc.relay_side_m, -sp.sc.relay_side_m):
                tr, info = sp.spare_relay_track("S", key, (-362.0, 15.0), H - 160.0, H, side)
                for n, (x, y, z) in enumerate(tr.xyz):
                    if z > 1.0 and g.t(tr.i0 + n) < info["down_t"]:
                        worst = min(worst, fence.depth(float(x), float(y)))
    assert worst > -0.5, worst


def test_nearest_miss_reports_the_closest_reason():
    """T9-76: a refused handover reports the try that came nearest to working, not the last one
    (the last relay angle tried is often outside the fence, which hid the real reason)."""
    from mission.swap_plan import nearest_miss
    whys = ["separation 13.5 m ('a', 'b', 1.0)", "relay side point outside the fence",
            "spare x not ready (900 > 800)", "separation 21.2 m ('c', 'd', 2.0)",
            "relay side point outside the fence"]
    assert nearest_miss(whys).startswith("separation 21.2")
    assert nearest_miss(["relay side point outside the fence", "spare x not ready (9 > 8)"]).endswith("(9 > 8)")
    assert nearest_miss(["relay side point outside the fence", "relay spare late"]) == "relay spare late"
    assert nearest_miss(["relay side point outside the fence"]) == "relay side point outside the fence"
    assert nearest_miss([], "keep") == "keep"


# ---------------------------------------------------------------------------------------------
# T9-78: every new flight of a handover is fence-checked when the handover is placed
# ---------------------------------------------------------------------------------------------
def test_track_fence_depth_finds_the_worst_airborne_sample(planner_v):
    from mission.swap_plan import Track
    sp, plan = planner_v
    assert sp.sc.track_fence_m == 0.0                    # (on in mission.yaml)
    inside = Track("A", "spare", 0, [-300.0] * 4, [0.0] * 4, [30.0] * 4)
    # B leaves the fence (y 60 at x -340: the V there is only ~+-30 m wide) but only while on the
    # ground at the first sample (z 0, not airborne): that sample must not count
    outside = Track("B", "tired", 0, [-340.0, -340.0, -340.0], [60.0, 0.0, 60.0], [0.0, 30.0, 30.0])
    d_in, who_in = sp.tracks_fence_depth([inside])
    assert who_in == "A" and d_in > 0
    d, who = sp.tracks_fence_depth([inside, outside])
    assert who == "B" and d < 0 and d == pytest.approx(plan.fence.depth(-340.0, 60.0))
    ground_only = Track("C", "tired", 0, [-340.0], [60.0], [0.0])
    assert sp.tracks_fence_depth([ground_only])[1] is None


def test_track_fence_check_off_returns_none(planner_v, monkeypatch):
    sp, _plan = planner_v
    monkeypatch.setattr(sp.sc, "track_fence_m", None)
    from mission.swap_plan import Track
    assert sp.tracks_fence_depth([Track("A", "spare", 0, [-340.0], [60.0], [30.0])]) is None


def test_track_fence_setting_is_read():
    from mission.settings import load_params
    from mission.swaps import SwapCfg
    cfg = _cfg("inflight")
    params = load_params(cfg["params_file"])
    assert SwapCfg(cfg, params).track_fence_m == float(cfg["swaps"]["track_fence_m"])
    cfg["swaps"] = dict(cfg["swaps"], track_fence_m=None)
    assert SwapCfg(cfg, params).track_fence_m is None


# ---------------------------------------------------------------------------------------------
# T9-79: after round 1, a late position may undo the last handover(s) and the walk goes on
# ---------------------------------------------------------------------------------------------
def _later_with_fakes(sp, monkeypatch, budget):
    """schedule() without the first round, rescue off, with fakes: the most urgent position
    fits only once at least one later handover has been undone (stands in for 'the last
    handover's flights were in its way'); every other handover fits anywhere. Returns
    (problems, jobs, that position, every commit in order (position, H), undone ones too)."""
    class New:
        def __init__(self, handover_t, num, pos, kind):
            self.handover_t, self.num, self.pos, self.kind = handover_t, num, pos, kind

    need = sp.end_need()
    dl = {q: sp.deadline(q[0], q[1], sp.takeoff[sp.roster[q[0]][q[1]]]) for q in need}
    target = min(dl, key=dl.get)
    commits = []

    def fake_try(p, H, tired, *a):
        if p == target and getattr(sp, "later_undos", 0) == 0:
            sp._why = "fake: blocked by the last handover"
            return None
        return {"H": H}

    def fake_commit(ok, p, num, holder, t_off, deadline, pool, occ, tracks, windows, skips, ops, jobs, log):
        new = New(ok["H"], num, p, p[0])
        holder[p] = new
        t_off[new] = 1e9                     # (never needs another relief)
        jobs.append(new)
        commits.append((p, ok["H"]))
        return ok["H"]

    monkeypatch.setattr(sp, "try_job", fake_try)
    monkeypatch.setattr(sp, "_commit", fake_commit)
    monkeypatch.setattr(sp.sc, "round1_even", False)
    monkeypatch.setattr(sp.sc, "rescue_window_s", 0.0)
    monkeypatch.setattr(sp.sc, "later_backtracks", budget)
    jobs, problems = sp.schedule(45.0, {}, seed=0)
    return problems, jobs, target, commits


def test_later_backtracking_off_declares_the_position_late(planner_v, monkeypatch):
    sp, _plan = planner_v
    problems, _jobs, target, _c = _later_with_fakes(sp, monkeypatch, 0)
    assert problems and "not relieved by its deadline" in problems[0] and f"{target[0]} {target[1]}" in problems[0]
    assert sp.later_undos == 0


def test_later_backtracking_undoes_and_replaces(planner_v, monkeypatch):
    sp, _plan = planner_v
    problems, jobs, target, commits = _later_with_fakes(sp, monkeypatch, 5)
    assert problems == []
    assert sp.later_undos == 1
    pos = [j.pos for j in jobs]
    assert len(pos) == len(set(pos)) and target in pos       # every position once, nobody doubled
    # the undone handover was committed twice; its final time is away from the undone one
    twice = [p for p in set(c[0] for c in commits) if sum(1 for c in commits if c[0] == p) == 2]
    assert len(twice) == 1 and len(commits) == len(jobs) + 1
    first, final = [h for p, h in commits if p == twice[0]]
    assert abs(final - first) >= sp.sc.round1_backtrack_jump_s - 1e-9
    assert next(j.handover_t for j in jobs if j.pos == twice[0]) == final
    hs = sorted(j.handover_t for j in jobs)
    assert all(b - a >= sp.sc.min_gap_s - 1e-9 for a, b in zip(hs, hs[1:]))   # the gap rule still holds


# ---------------------------------------------------------------------------------------------
# T9-80: the radio check runs when a handover is placed
# ---------------------------------------------------------------------------------------------
def _flat_track(sp, name, x, y, z, t_from, secs):
    from mission.swap_plan import Track
    i0 = sp.grid.i(t_from)
    n = int(secs / sp.grid.dt)
    return Track(name, "spare", i0, [x] * n, [y] * n, [z] * n)


def test_track_radio_flags_a_drone_out_of_reach(planner_v, monkeypatch):
    sp, plan = planner_v
    monkeypatch.setattr(sp.sc, "track_radio", True)
    gx, gy, _gz = plan.gcs_xyz
    t = sp.t0 + 600.0
    near = _flat_track(sp, "near", gx + 10.0, gy, 50.0, t, 20.0)
    far = _flat_track(sp, "far", 2000.0, 2000.0, 50.0, t, 20.0)
    assert sp.tracks_radio_cut([near], [], [], []) is None          # next to the GCS: connected
    cut = sp.tracks_radio_cut([far], [], [], [])
    assert cut is not None and "far" in cut[1] and t - 1.0 <= cut[0] <= t + 20.0
    # a committed track that is cut off counts too (it is in the span)
    assert sp.tracks_radio_cut([near], [], [], [far]) is not None
    monkeypatch.setattr(sp.sc, "track_radio", False)
    assert sp.tracks_radio_cut([far], [], [], []) is None           # off: no check (old behaviour)


def test_track_radio_config_and_nearest_miss_rank():
    from mission.settings import load_params
    from mission.swap_plan import nearest_miss
    from mission.swaps import SwapCfg
    cfg = _cfg("inflight")
    params = load_params(cfg["params_file"])
    assert SwapCfg(cfg, params).track_radio == bool(cfg["swaps"]["track_radio"])
    cfg["swaps"] = dict(cfg["swaps"])
    cfg["swaps"].pop("track_radio")
    assert SwapCfg(cfg, params).track_radio is False
    assert nearest_miss(["separation 23.0 m (a, b, 1.0)", "radio cut-off at 10.0 s ['x']"]).startswith("radio")


# ---------------------------------------------------------------------------------------------
# T9-81: the search's independent check of a saved schedule really runs
# ---------------------------------------------------------------------------------------------
def test_verify_saved_rebuilds_the_first_complete_schedule():
    import json
    import os
    from mission.settings import load_params
    from mission.swap_plan import verify_saved
    from mission.swaps import apply_inflight_layers
    from mission.tools.t6a_dry_run import kit_manifest
    path = "runs/swap_plans/rev2_t80_106/ok_11_50_106.json"
    assert os.path.exists(path)
    cfg = _cfg("inflight")
    # (T9-99: this schedule was made before the lane-ahead rule; every check it was made under
    # must pass - rule off - and the new rule must flag it: its relay 3 handovers break it)
    # (T9-109: nor the hold rule that replaced it: lane_rule "strip" with the strip off = no lane rule)
    cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=4.0, lane_ahead_clear_m=None, lane_rule="strip")
    apply_inflight_layers(cfg)
    params = load_params(cfg["params_file"])
    data = json.load(open(path))
    ver = verify_saved(data, cfg, params, kit_manifest(24))
    failed = [k for k, v in ver.items() if not v["pass"]]
    assert ver and not failed, failed
    assert "lane_ahead" not in ver
    cfg_on = _cfg("inflight")
    cfg_on["swaps"] = dict(cfg_on["swaps"], sep_margin_m=4.0, lane_rule="strip")
    apply_inflight_layers(cfg_on)
    ver_on = verify_saved(data, cfg_on, params, kit_manifest(24))
    assert ver_on["lane_ahead"]["pass"] is False
    assert ver["separation"]["min_m"] >= params["R_SAFE"] + 4.0 - 1e-6
    # a broken copy (one handover 200 s late) must fail the rebuild's checks
    bad = json.loads(json.dumps(data))
    bad["jobs"][5]["handover_t"] += 200.0
    ver2 = verify_saved(bad, cfg, params, kit_manifest(24))
    assert not all(v["pass"] for v in ver2.values())


# ----- T9-82: a dry run on a machine too busy for its radio model is INVALID, not a failure -----
def test_dry_health_flags_old_heartbeats_and_slow_radio():
    from analysis.dry_health import judge
    ok = judge([0.2, 0.21, 0.25, 0.3], [20.0, 19.9, 20.1])
    assert ok["valid"] and not ok["why"]
    old = judge([1.2, 1.5, 1.8, 2.9], [20.0, 19.9, 20.1])           # b001: heartbeats 1.5 s old
    assert not old["valid"] and "heartbeats" in old["why"][0]
    slow = judge([0.2, 0.2, 0.2], [13.9, 14.5, 15.0])               # radio ticks behind
    assert not slow["valid"] and "radio" in slow["why"][0]
    assert judge([], [])["valid"]                                   # nothing measured: no verdict


def test_dry_health_reads_a_run_folder(tmp_path):
    from analysis.dry_health import health
    rows = ["t_common_s,gps_time_s,gps_source,observer,subject,est_x,est_y,est_z,age_s,stale,"
            "true_x,true_y,true_z,error_m"]
    for i in range(50):
        rows.append(f"{100 + i},,,a,b,0,0,0,1.5,0,0,0,0,0")              # drone-to-drone: old
        rows.append(f"{100 + i},,,GCS,b,0,0,0,0.1,0,0,0,0,0")           # the GCS is left out
    (tmp_path / "tables.csv").write_text("\n".join(rows) + "\n")
    (tmp_path / "events.jsonl").write_text(
        '{"t_common_s": 110, "kind": "loop_rate", "radio_ticks_per_sim_s": 20.0}\n')
    h = health(str(tmp_path))
    assert not h["valid"] and h["median_table_age_s"] == 1.5 and h["table_rows"] == 50


# ----- T9-83: the run keeps the plan's own separation margin at the pads -----------------------
def test_schedule_margin_from_file_or_search_args(tmp_path):
    import json
    from mission.swap_plan import schedule_margin
    p = tmp_path / "ok_11_50_1.json"
    assert schedule_margin(str(p), {}) is None                             # nothing recorded
    (tmp_path / "search_args.json").write_text(json.dumps({"swaps": {"sep_margin_m": 4.0}}))
    assert schedule_margin(str(p), {}) == 4.0                              # older searches
    assert schedule_margin(str(p), {"sep_margin_m": 4.5}) == 4.5           # its own wins


def test_loading_a_schedule_sets_the_run_margin_to_the_plans(tmp_path):
    import shutil
    from mission.settings import load_params
    from mission.swap_plan import plan_swap_mission
    from mission.swaps import SwapCfg, apply_inflight_layers
    from mission.tools.t6a_dry_run import kit_manifest
    src = "runs/swap_plans/rev2_t80_106/"
    shutil.copy(src + "ok_11_50_106.json", tmp_path / "ok.json")
    shutil.copy(src + "search_args.json", tmp_path / "search_args.json")
    cfg = _cfg("inflight")
    assert cfg["swaps"]["sep_margin_m"] == 6.0                            # the yaml's (Review 2)
    cfg["swaps"]["schedule_file"] = str(tmp_path / "ok.json")
    apply_inflight_layers(cfg)
    params = load_params(cfg["params_file"])
    msgs = []
    plan_swap_mission(cfg, params, kit_manifest(24), log=msgs.append)
    assert cfg["swaps"]["sep_margin_m"] == 4.0                            # planned at + 4 m
    assert any("T9-83" in m for m in msgs)
    sc = SwapCfg(cfg, params)
    assert sc.margin_m == 4.0 and sc.depart_block_m == params["R_SAFE"] + 4.0


def test_depart_block_radius_setting():
    from mission.settings import load_params
    from mission.swaps import SwapCfg
    cfg = _cfg("inflight")
    params = load_params(cfg["params_file"])
    assert SwapCfg(cfg, params).depart_block_m == params["R_SAFE"] + cfg["swaps"]["sep_margin_m"]
    cfg["swaps"]["depart_block_extra_m"] = 10.0                           # the old T9-45 value
    assert SwapCfg(cfg, params).depart_block_m == params["R_SAFE"] + 10.0


def test_descent_waits_only_for_departures_within_the_plans_margin():
    """b004: spare 22 climbing on a pad 25.5 m from the lander's pad held the lander 58 s
    (T9-45 at R_SAFE + 10 m); the plan allows that at R_SAFE + 4 m. Closer still waits."""
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    d = SwapDrone.__new__(SwapDrone)
    d.sc = SimpleNamespace(r_safe=20.0, depart_block_m=24.0, land_s=3.0,
                           rule_pad_occupied=True, pad_occupied_m=3.0, low_z=21.0)    # (T9-117 fields)
    d.mcfg = {"recall_descent_mps": 3.0}
    d.clock = lambda: 100.0
    d.name, d.lost, d.home_pad = "lander", set(), (-356.0, -9.0)
    d.column_conflict = lambda xy, prof, T: None
    box = {}
    d.table = SimpleNamespace(names=lambda: ["spare"], get=lambda n: box["e"])
    box["e"] = SimpleNamespace(recv_t=99.5, state="taking_off", x=-374.0, y=9.0, z=30.0)    # 25.5 m away
    assert d.descent_busy(74.0) is None
    box["e"] = SimpleNamespace(recv_t=99.5, state="job_out", x=-356.0, y=12.0, z=47.0)      # 21 m away
    assert d.descent_busy(74.0) == "spare"
    box["e"] = SimpleNamespace(recv_t=99.5, state="job_out", x=-356.0, y=12.0, z=55.0)      # above 50 m
    assert d.descent_busy(74.0) is None


# ----- T9-85: the START shift follows the formation's real take-offs ----------------------------
def _shift_gcs(extrapolate=True):
    from types import SimpleNamespace
    from mission.agents.swap_gcs import SwapGcs
    g = SwapGcs.__new__(SwapGcs)
    # planned take-offs every 32.6 s (the plan's model); the run's slots take 37 s
    g.schedule = SimpleNamespace(takeoff={f"d{i}": 32.6 * i for i in range(9)}, t0=400.0)
    g.sc = SimpleNamespace(shift_from_takeoffs=True, shift_extrapolate=extrapolate)
    g.real_takeoff = {}
    g.first_takeoffs = {}
    g.t0s = {}
    g.shift = None
    g.name = "GCS"
    g.log = SimpleNamespace(event=lambda *a, **k: None)
    return g


def test_t9_85_shift_follows_real_takeoffs():
    g = _shift_gcs()
    g.first_takeoffs[1] = 100.0
    g.real_takeoff["d0"] = 100.0
    g.update_shift(100.0)
    assert g.shift == pytest.approx(100.0)                     # the old first estimate
    for i in range(1, 4):                                      # three more take-offs, 37 s apart
        g.real_takeoff[f"d{i}"] = 100.0 + 37.0 * i
    g.update_shift(211.0)
    # latest lateness 111 - 97.8 = 13.2 s more than the first; 4.4 s per slot, 5 slots to come
    assert g.shift == pytest.approx(100.0 + 13.2 + 13.2 / 97.8 * (8 * 32.6 - 97.8), rel=1e-6)
    for i in range(4, 9):
        g.real_takeoff[f"d{i}"] = 100.0 + 37.0 * i
    g.update_shift(400.0)
    assert g.shift == pytest.approx(100.0 + 8 * 4.4, rel=1e-6)   # all seen: exactly the last one's
    g.t0s[1] = 400.0 + 200.0                                   # START: the real value wins
    g.update_shift(600.0)
    assert g.shift == pytest.approx(200.0)
    g.real_takeoff["d8"] = 900.0                               # after START nothing moves it again
    g.update_shift(901.0)
    assert g.shift == pytest.approx(200.0)


def test_t9_85_shift_corrects_both_ways_and_can_be_off():
    g = _shift_gcs(extrapolate=False)
    g.first_takeoffs[1] = 100.0
    g.real_takeoff["d0"] = 100.0
    g.update_shift(100.0)
    g.real_takeoff["d1"] = 130.0                               # a faster slot (30 s vs 32.6)
    g.update_shift(130.0)
    assert g.shift == pytest.approx(130.0 - 32.6)
    g.real_takeoff["d2"] = 180.0                               # 180 - 65.2 = 114.8, no extrapolation
    g.update_shift(180.0)
    assert g.shift == pytest.approx(114.8)
    g3 = _shift_gcs()                                          # one long first slot over-predicts ...
    g3.first_takeoffs[1] = 100.0
    g3.real_takeoff["d0"] = 100.0
    g3.update_shift(100.0)
    g3.real_takeoff["d1"] = 142.6                              # 10 s long: x 7 slots to come
    g3.update_shift(143.0)
    assert g3.shift == pytest.approx(110.0 + 10.0 * 7, rel=1e-6)
    g3.real_takeoff.update({f"d{i}": 142.6 + 32.6 * (i - 1) for i in range(2, 9)})
    g3.update_shift(400.0)                                     # ... the later normal slots correct it
    assert g3.shift == pytest.approx(110.0)
    g2 = _shift_gcs()
    g2.sc.shift_from_takeoffs = False
    g2.first_takeoffs[1] = 100.0
    g2.real_takeoff.update({"d0": 100.0, "d1": 160.0})
    g2.update_shift(160.0)
    g2.update_shift(161.0)
    assert g2.shift == pytest.approx(100.0)


# ----- T9-87: after the handover the side point moves with the computed place ---------------------
def _side_drone(heard_xy, heard_v=(0.0, 0.0)):
    """A SwapDrone stub: computed place of relay 1 at (100 - 9 t, 0) moving at -9 m/s in x; the old
    relay heard at heard_xy (stopped: a safety hold)."""
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone, SWAP_CHAIN_STATES
    d = SwapDrone.__new__(SwapDrone)
    d.name, d.lost = "spare", set()
    d.sc = SimpleNamespace(relay_side_m=28.0)
    d.relay_target = lambda now, exact=False: ((100.0 - 9.0 * now, 0.0, 20.0), (-9.0, 0.0), 1, 4)
    d.others = lambda now, v=False: {"old": (heard_xy[0], heard_xy[1], 30.0, heard_v[0], heard_v[1], 2.5)}
    d.table = SimpleNamespace(get=lambda n: SimpleNamespace(state=next(iter(SWAP_CHAIN_STATES))))
    geo = SimpleNamespace(point=lambda end, r, n: (0.0, 10.0 * r, 20.0))     # chain along +y
    d.plan = SimpleNamespace(relay_geo=geo, gcs_xyz=(0.0, -100.0, 0.0))
    d.line_end = lambda now: (0.0, 500.0)
    return d


def test_t9_87_relay_lag_is_heard_minus_computed():
    d = _side_drone((95.0, 2.0))
    assert d.relay_lag(0.0, "old") == pytest.approx((-5.0, 2.0))
    assert d.relay_lag(0.0, None) is None
    d.lost = {"old"}
    assert d.relay_lag(0.0, "old") is None


def test_t9_87_anchored_side_point_keeps_moving_when_the_old_relay_stops():
    d = _side_drone((95.0, 0.0))                       # the old relay stopped at x = 95
    lag = d.relay_lag(0.0, "old")                      # (-5, 0) at the handover
    # 2 s later: beside the HEARD relay (T9-63 rule) the point has not moved ...
    x_heard = d.relay_side_point(2.0, 1.0, "old")[0]
    x_heard0 = d.relay_side_point(0.0, 1.0, "old")[0]
    assert x_heard == pytest.approx(x_heard0)
    # ... the anchored point moved with the computed place (-18 m) and keeps its velocity
    x, y, vx, vy = d.relay_side_point(2.0, 1.0, "old", anchor=lag)
    assert x == pytest.approx(x_heard0 - 18.0)
    assert (vx, vy) == pytest.approx((-9.0, 0.0))
    x0 = d.relay_side_point(0.0, 1.0, "old", anchor=lag)[0]
    assert x0 == pytest.approx(x_heard0)               # no jump at the handover


def test_t9_87_and_t9_88_settings_default_on():
    from mission.settings import load_params
    from mission.swaps import SwapCfg
    cfg = _cfg("inflight")
    sc = SwapCfg(cfg, load_params(cfg["params_file"]))
    assert sc.slide_anchor is True and sc.out_on_plan is True
    cfg["swaps"]["relay_slide_anchor"] = False
    cfg["swaps"]["out_on_plan"] = False
    sc = SwapCfg(cfg, load_params(cfg["params_file"]))
    assert sc.slide_anchor is False and sc.out_on_plan is False


# ----- T9-88: a spare leaves the top of its climb on the plan's clock -----------------------------
def _out_drone(now, launch_t, out_on_plan=True):
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    d = SwapDrone.__new__(SwapDrone)
    d.name = "spare"
    d.sc = SimpleNamespace(overhead=8.0, out_alt=47.0, climb=2.5, v=9.0, start_a=1.5, a=2.0,
                           out_on_plan=out_on_plan)
    d.plan = SimpleNamespace(out_alt=47.0)
    d.mcfg = {"start_accel_mps2": 1.5}
    d.pad = (-374.0, 15.0)
    d.job = {"launch_t": launch_t} if launch_t is not None else {}
    clock = {"t": now}
    d.clock = lambda: clock["t"]
    d.stop_event = SimpleNamespace(is_set=lambda: False)
    d.drone = SimpleNamespace(motion=SimpleNamespace(rate_hz=10.0),
                              telemetry=lambda: SimpleNamespace(x=-374.0, y=15.0, z=47.0))
    d.poll = lambda: None
    calls = {"hover": 0, "legs": [], "path": None, "events": []}

    def tick(rate):
        clock["t"] += 1.0 / rate

    def hover(*a, **k):
        calls["hover"] += 1

    def path(pts, z, start_accel=None):
        calls["path"] = (list(pts), clock["t"])

    d._sleep_tick = tick
    d.send_checked = hover
    d.fly_leg = lambda x, y, z, start_accel=None: calls["legs"].append((x, y))
    d.fly_path = path
    d.log = SimpleNamespace(event=lambda t, kind, **k: calls["events"].append(kind))
    return d, calls


def test_t9_88_depart_time_is_the_planners_gate_leg_start():
    from mission.mission_plan import start_stop_time
    d, _c = _out_drone(0.0, 100.0)
    want = 100.0 + 8.0 + 47.0 / 2.5 + start_stop_time(3.0, 9.0, 1.5, 2.0)
    assert d.out_depart_t(d.job, 12.0) == pytest.approx(want)
    assert d.out_depart_t({}, 12.0) is None


def test_t9_88_early_spare_hovers_until_the_plan_then_flies_one_route():
    d, c = _out_drone(120.0, 100.0)                    # top reached at 120, planned departure ~129.6
    dep = d.out_depart_t(d.job, 12.0)
    d.fly_job_out(12.0, -300.0)
    assert c["hover"] > 0 and c["legs"] == []
    pts, t_go = c["path"]
    assert pts == [(-374.0, 12.0), (-300.0, 12.0)]     # pad -> track -> gate as one route
    assert dep <= t_go < dep + 0.2
    assert "out_on_plan_wait" in c["events"]


def test_t9_88_late_spare_goes_at_once_and_off_keeps_the_two_legs():
    d, c = _out_drone(140.0, 100.0)                    # already late: no hover
    d.fly_job_out(12.0, -300.0)
    assert c["hover"] == 0 and c["path"][1] == pytest.approx(140.0)
    assert "out_on_plan_late" in c["events"]
    d, c = _out_drone(120.0, 100.0, out_on_plan=False)
    d.fly_job_out(12.0, -300.0)
    assert c["legs"] == [(-374.0, 12.0), (-300.0, 12.0)] and c["path"] is None and c["hover"] == 0


# ----- T9-89: a relieved relay's climb check moves with its place ---------------------------------
def _column_drone(other):
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    d = SwapDrone.__new__(SwapDrone)
    d.sc = SimpleNamespace(r_safe=20.0, margin_m=4.0, column_predict_s=10.0)
    d.fcfg = {"airborne_above_m": 1.0}
    d.clock = lambda: 0.0
    d.others = lambda now, v=False: {"spare": other}
    return d


def test_t9_89_moving_column_ignores_a_drone_riding_with_the_chain():
    """b008: spare 22 riding out at 47 m at the chain's speed, 60 m behind relay 3's place:
    straight up over a FIXED point it passes over us after ~7 s; climbing with the moving place
    (as the relay really does, T9-74) it stays 60 m behind."""
    prof = lambda t: min(70.0, 20.0 + 2.5 * t)
    d = _column_drone((-60.0, 10.0, 47.0, 9.0, 0.0, 0.0))   # moves +x at 9 m/s, 60 m behind
    assert d.column_conflict((0.0, 0.0), prof, 22.0) == "spare"
    assert d.column_conflict((0.0, 0.0), prof, 22.0, vel=(9.0, 0.0)) is None


def test_t9_89_moving_column_still_sees_a_real_crossing():
    prof = lambda t: min(70.0, 20.0 + 2.5 * t)
    d = _column_drone((0.0, 5.0, 47.0, 9.0, 0.0, 0.0))      # 5 m to the side, same speed: real
    assert d.column_conflict((0.0, 0.0), prof, 22.0, vel=(9.0, 0.0)) == "spare"


# ----- T9-90: no slide by time-out while the old relay is heard and low ---------------------------
def _slide_drone(wait_heard=True):
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    d = SwapDrone.__new__(SwapDrone)
    d.lost = set()
    d.sc = SimpleNamespace(relay_slide_z=36.0, slide_wait_heard=wait_heard, slide_unheard_s=3.0)
    return d


def test_t9_90_slide_waits_for_a_heard_low_old_relay():
    from types import SimpleNamespace
    d = _slide_drone()
    low = SimpleNamespace(z=20.0, recv_t=99.5)
    assert d.slide_may_start(low, "old", 100.0, 70.0, 21.4) is False          # timed out, but heard
    assert d.slide_may_start(SimpleNamespace(z=20.0, recv_t=95.0), "old", 100.0, 70.0, 21.4) is True
    assert d.slide_may_start(SimpleNamespace(z=36.5, recv_t=99.5), "old", 75.0, 70.0, 21.4) is True
    assert d.slide_may_start(None, "old", 71.0, 70.0, 21.4) is True
    assert d.slide_may_start(low, "old", 80.0, 70.0, 21.4) is False           # before the time-out
    d.lost = {"old"}
    assert d.slide_may_start(low, "old", 71.0, 70.0, 21.4) is True


def test_t9_90_off_is_the_old_plain_time_out():
    from types import SimpleNamespace
    d = _slide_drone(wait_heard=False)
    assert d.slide_may_start(SimpleNamespace(z=20.0, recv_t=99.5), "old", 100.0, 70.0, 21.4) is True


def test_t9_89_t9_90_settings():
    from mission.settings import load_params
    from mission.swaps import SwapCfg
    cfg = _cfg("inflight")
    sc = SwapCfg(cfg, load_params(cfg["params_file"]))
    assert sc.follow_climb_check is True and sc.slide_wait_heard is True and sc.slide_unheard_s == 3.0


# ----- D57 (T9 Review 3): run-time buffer, runs continue past breaches, COMMAND / PHYSICS tags -----
def test_d57_runtime_buffer_only_for_the_agents_in_inflight_mode():
    from mission.settings import load_params, runtime_params
    cfg = _cfg("inflight")
    p = load_params(cfg["params_file"])
    rt = runtime_params(p, cfg)
    assert cfg["safety"]["runtime_buffer_m"] == 1.0
    assert rt["R_SAFE"] == p["R_SAFE"] + 1.0 and rt["R_SAFE_PASS"] == p["R_SAFE"]
    assert p["R_SAFE"] == load_params(cfg["params_file"])["R_SAFE"]          # the real value untouched
    assert runtime_params(p, _cfg("two_sortie"))["R_SAFE"] == p["R_SAFE"]     # other modes: no buffer


def test_d57_separation_stop_distance():
    from mission.settings import separation_stop_m
    assert separation_stop_m(_cfg("inflight")) == 5.0
    assert separation_stop_m(_cfg("two_sortie")) is None


class _NoFence:
    def violation(self, x, y, z):
        return None


def test_d57_monitor_continues_logs_episodes_and_stops_only_within_5_m():
    from mission.run import HarnessMonitor
    m = HarnessMonitor("test", 20.0, 5.5, 1.0, _NoFence(), stop_within_m=5.0)
    far = {"a": (0, 0, 20), "b": (30, 0, 20)}
    m.check(far, 1.0)
    assert m.check({"a": (0, 0, 20), "b": (19.5, 0, 20)}, 2.0)            # episode starts: reported once
    assert not m.check({"a": (0, 0, 20), "b": (19.0, 0, 20)}, 2.1)        # same episode: not again
    assert not m.should_stop
    m.check(far, 3.0)
    ep = m.pop_ended()
    assert len(ep) == 1 and ep[0]["min_m"] == 19.0 and ep[0]["at"] == 2.1 and ep[0]["end"] == 3.0
    m.check({"a": (0, 0, 20), "b": (4.0, 0, 20)}, 4.0)
    assert m.should_stop and len(m.breaches) == 2


def test_d57_dry_never_stops_and_old_rule_unchanged():
    from mission.run import HarnessMonitor
    m = HarnessMonitor("test", 20.0, 5.5, 1.0, _NoFence(), stop_within_m=0.0)
    m.check({"a": (0, 0, 20), "b": (0.5, 0, 20)}, 1.0)
    assert not m.should_stop and m.breaches
    old = HarnessMonitor("test", 20.0, 5.5, 1.0, _NoFence())
    old.check({"a": (0, 0, 20), "b": (19.9, 0, 20)}, 1.0)
    assert old.should_stop


def _tel_run(tmp_path, b_cmd_offset):
    """Two drones on a line: b's ACTUAL track comes to 19 m of a; its setpoint is offset by
    b_cmd_offset (m, along x) from its actual position."""
    import csv
    import json
    d = tmp_path / "run"
    d.mkdir()
    cols = ["t_common_s", "drone", "state", "x", "y", "z", "cmd_x", "cmd_y", "cmd_z"]
    with open(d / "telemetry.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for i in range(0, 101):
            t = i * 0.2
            xb = 30.0 - 11.0 * min(1.0, t / 10.0)                    # 30 m -> 19 m at t = 10 s, then holds
            w.writerow([t, "a", "sweeping", 0, 0, 20, 0, 0, 20])
            w.writerow([t, "b", "on_station", xb, 0, 20, xb + b_cmd_offset, 0, 20])
    (d / "summary.json").write_text(json.dumps({"params": {"R_SAFE": 20.0}}))
    (d / "events.jsonl").write_text("")
    return str(d)


def test_d57_breach_tag_command_and_physics(tmp_path):
    from analysis.breach_tag import tag_run
    phys = tag_run(_tel_run(tmp_path / "p" if (tmp_path / "p").mkdir() is None else None, 4.0))
    assert phys["count"] == 1 and phys["physics"] == 1 and phys["episodes"][0]["tag"] == "PHYSICS"
    assert abs(phys["episodes"][0]["closest_m"] - 19.0) < 0.05
    cmd = tag_run(_tel_run(tmp_path / "c" if (tmp_path / "c").mkdir() is None else None, 0.0))
    assert cmd["command"] == 1 and cmd["episodes"][0]["cmd_min_in_window_m"] < 21.0


class _EdgeFence:
    """Outside when x > 100; the violation text names the metres outside."""
    def violation(self, x, y, z):
        return f"outside geofence: ({x}, {y}) is {x - 100:.1f} m outside the corridor/forest polygon" if x > 100 else None


def test_t9_97_small_fence_exit_is_one_episode_and_does_not_stop():
    from mission.run import HarnessMonitor
    m = HarnessMonitor("test", 20.0, 5.5, 1.0, _EdgeFence(), stop_within_m=0.0, fence_stop_out_m=5.0)
    assert m.check({"a": (100.3, 0, 20)}, 1.0)               # reported once ...
    assert not m.check({"a": (100.6, 0, 20)}, 1.1)           # ... not again in the same episode
    m.check({"a": (99.0, 0, 20)}, 1.2)
    ep = m.pop_ended()
    assert len(ep) == 1 and ep[0]["max_out_m"] == 0.6 and not m.should_stop and m.breaches
    m.check({"a": (106.0, 0, 20)}, 2.0)                      # beyond 5 m outside: stop
    assert m.should_stop


def test_t9_97_settings():
    from mission.settings import fence_stop_out_m
    assert fence_stop_out_m(_cfg("inflight")) == 5.0 and fence_stop_out_m(_cfg("two_sortie")) is None


def test_t9_98_schedule_names_mapped_by_spawn_pad():
    import copy as _c
    import json
    from mission.swap_plan import rename_schedule
    from mission.tools.t6a_dry_run import kit_manifest
    data = json.load(open("runs/swap_plans/rev2_w100b/ok_11_45_51.json"))
    m = kit_manifest(24)
    same, ren = rename_schedule(_c.deepcopy(data), m)
    assert ren == {} and same == data                                  # dry-run fleet: unchanged
    lab = _c.deepcopy(m)
    for v in lab["vehicles"]:
        v["name"] = v["name"].replace("ardupilot_iris_gimbal_", "lab_iris_gimbal_nocam_")
    lab["vehicles"].reverse()                                          # order must not matter: pads decide
    out, ren = rename_schedule(_c.deepcopy(data), lab)
    assert len(ren) == 24 and ren["ardupilot_iris_gimbal_17"] == "lab_iris_gimbal_nocam_17"
    assert "ardupilot_iris_gimbal" not in json.dumps(out)
    assert out["jobs"][0]["spare"] == "lab_iris_gimbal_nocam_17" and "lab_iris_gimbal_nocam_2" in out["spares"]
    bad = _c.deepcopy(lab)
    bad["vehicles"][0]["spawn"]["enu"][0] += 50.0
    import pytest
    with pytest.raises(ValueError):
        rename_schedule(_c.deepcopy(data), bad)


# ---------------------------------------------------------------------------------------------
# T9-99: the lane ahead of a sweeping surveyor stays free of relay spares (b009)
# ---------------------------------------------------------------------------------------------
def test_t9_99_lane_ahead_flags_a_relay_spare_ahead_of_a_surveyor(planner_v):
    from mission.swap_plan import Track
    sp, plan = planner_v
    assert sp.sc.lane_ahead_m == 60.0 and sp.sc.lane_strip_m == 24.0
    g = sp.grid
    # a moment when the line is moving: find a sample with a clear direction
    i = g.i(sp.t0 + 0.5 * sp.pass_s)
    dr = sp.line_dir(i)
    assert dr in (1, -1)
    lane, lx = sorted(plan.lane_x.items())[0]
    y = sp.ly[i]
    ahead = Track("R", "spare", i, [lx + 8.0], [y + dr * 30.0], [sp.sc.alt])
    ahead.job_kind = "relay"
    la = sp.tracks_lane_ahead([ahead])
    assert la is not None and abs(la[0] - 30.0) < 1e-6 and la[1][1] == lane
    # behind the surveyor, beside the strip, above the survey layer, or a surveyor job: no flag
    behind = Track("R", "spare", i, [lx + 8.0], [y - dr * 30.0], [sp.sc.alt])
    beside = Track("R", "spare", i, [lx + 30.0], [y + dr * 30.0], [sp.sc.alt])
    high = Track("R", "spare", i, [lx + 8.0], [y + dr * 30.0], [47.0])
    for t in (behind, beside, high):
        t.job_kind = "relay"
        assert sp.tracks_lane_ahead([t]) is None
    surv = Track("S", "spare", i, [lx + 8.0], [y + dr * 30.0], [sp.sc.alt])
    assert sp.tracks_lane_ahead([surv]) is None


def test_t9_99_relay_spare_tracks_are_marked_and_the_check_can_be_off(planner_v):
    sp, plan = planner_v
    H = sp.t0 + 2 * sp.pass_s
    tr, _info = sp.spare_relay_track("S", 1, (-362.0, 15.0), H - 150.0, H, sp.sc.relay_side_m)
    assert getattr(tr, "job_kind", None) == "relay"
    old = sp.sc.lane_ahead_m
    try:
        sp.sc.lane_ahead_m = None
        assert sp.tracks_lane_ahead([tr]) is None
    finally:
        sp.sc.lane_ahead_m = old


def test_t9_99_line_dir_during_a_turn_is_the_next_direction(planner_v):
    sp, _plan = planner_v
    ly = sp.ly
    # find a stretch where the line stands still (a turn) with movement after it
    for i in range(2, len(ly) - 40):
        if abs(ly[i + 2] - ly[i - 2]) < 1e-6 and abs(ly[i + 40] - ly[i]) > 1.0:
            want = 1 if ly[i + 40] > ly[i] else -1
            assert sp.line_dir(i) == want
            return
    pytest.skip("no turn with a stand-still in this plan")


def test_t9_102_minus_90_puts_the_side_point_back_along_the_chain():
    """T9-102: angle -90 = the spare waits relay_side_m BACK along the chain (toward the previous
    relay / the GCS), the same point for either side, away from the line's lanes (rev2_la: relay 3's
    square side points were ahead of surveyor 0 in lane 0, or outside the fence)."""
    import numpy as np
    from mission.swaps import side_offset_vec
    u = np.array((0.8, 0.6))
    for sign in (1.0, -1.0):
        v = side_offset_vec(u, sign, 28.0, -90.0)
        assert np.allclose(v, -28.0 * u, atol=1e-9)


def test_t9_102_relay_3_side_point_at_minus_90_is_out_of_the_lane_strips(planner_v):
    """The last relay's -90 side point is farther from every lane than the relay's own place."""
    sp, plan = planner_v
    key = sorted(sp.roster["relay"])[-1]
    i = sp.grid.i(sp.t0 + 2 * sp.pass_s)
    place = sp.relay_place(i, key)
    q = sp.relay_side_xy(i, key, 1.0, -90.0)
    near = min(abs(place[0] - lx) for lx in plan.lane_x.values())
    near_q = min(abs(q[0] - lx) for lx in plan.lane_x.values())
    assert near_q >= near


# ----- T9-103: a yielder still held climbs out of the tie (shakedown 3 deadlock) -----------------
def _yield_stub(third=None):
    from mission.tests.test_d96_97 import surveyor_pair_stub
    from mission.tests.test_t7r2_agents import hear
    A, B = "lab_iris_gimbal_nocam_0", "lab_iris_gimbal_nocam_11"   # shakedown 3: 11 yielded to 0
    s = surveyor_pair_stub(B, A, (-358.4, 10.6), (-356.0, -12.1), 200.0)
    s._hold = [A, 150.0]
    s._mutual_yield, s._mutual_yield_t = A, 155.0
    if third is not None:
        hear(s.table, "lab_iris_gimbal_nocam_5", "outbound", 199.95, role="surveyor",
             x=third[0], y=third[1], z=third[2])
    return s


def test_t9_103_a_long_yielder_climbs_slowly():
    from mission.agents.flight import MissionDrone
    s = _yield_stub()
    up = MissionDrone.yield_climb_rate(s, 200.0, 45.0)
    assert up is not None and 0.0 < up <= s.mcfg["yield_climb_mps"]


def test_t9_103_no_climb_too_early_without_a_yield_or_at_the_top():
    from mission.agents.flight import MissionDrone
    s = _yield_stub()
    assert MissionDrone.yield_climb_rate(s, 156.0, 45.0) is None        # yielded only 1 s ago
    assert MissionDrone.yield_climb_rate(s, 200.0, 45.0 - s.mcfg["yield_climb_m"]) is None  # at the top
    s._mutual_yield = None
    assert MissionDrone.yield_climb_rate(s, 200.0, 45.0) is None


def test_t9_103_no_climb_toward_a_third_drone_above():
    from mission.agents.flight import MissionDrone
    s = _yield_stub(third=(-358.4, 18.0, 56.0))                        # 8 m off our column, 11 m up
    assert MissionDrone.yield_climb_rate(s, 200.0, 45.0) is None


# ----- T9-105: a relay spare that would be late is launched earlier and re-planned -----------------
def _late_relay_build(sp, monkeypatch, retries, extra_s=40.0):
    """One relay build for the last relay with the spare's arrival made extra_s later than the
    model says (as when it chases the moving side point); returns (result, launch times tried)."""
    real = sp.spare_relay_track
    tried = []

    def slow(name, key, pad, L, H, side=0.0, side_deg=0.0):
        tried.append(L)
        tr, info = real(name, key, pad, L, H, side, side_deg)
        return tr, dict(info, arrive_t=info["arrive_t"] + extra_s)
    monkeypatch.setattr(sp, "spare_relay_track", slow)
    monkeypatch.setattr(sp.sc, "relay_late_retries", retries)
    key = sorted(sp.roster["relay"])[-1]
    tired = sp.roster["relay"][key]
    pad = tuple(sorted(sp.pads_all)[0])
    occ = {q: [] for q in sp.pads_all}
    H = sp.t0 + 2 * sp.pass_s
    out = sp._build(("relay", key), H, 0.0, "spare_x", tired, pad, -math.inf, occ, [],
                    lambda *a: None, lambda *a: True, sp.sc.relay_side_m, 0.0)
    return out, tried, sp._why


def test_t9_105_off_a_late_relay_spare_fails_as_before(planner_v, monkeypatch):
    sp, _plan = planner_v
    out, tried, why = _late_relay_build(sp, monkeypatch, 0)
    assert out is None and why == "relay spare late" and len(tried) == 1


def test_t9_105_a_late_relay_spare_is_launched_earlier(planner_v, monkeypatch):
    sp, _plan = planner_v
    out, tried, why = _late_relay_build(sp, monkeypatch, 3)
    # each re-plan launches earlier by the lateness + the launch slack, never later
    assert len(tried) >= 2 and all(b <= a - sp.sc.launch_slack_s + 1e-6 for a, b in zip(tried, tried[1:]))
    assert len(tried) <= 1 + sp.sc.relay_late_retries


def test_t9_106_along_edge_side_point_is_straight_along_y():
    import numpy as np
    from mission.swaps import ALONG_EDGE_DEG, side_offset_vec
    u = np.array((0.8, -0.6))
    assert np.allclose(side_offset_vec(u, 1.0, 28.0, ALONG_EDGE_DEG), (0.0, 28.0))
    assert np.allclose(side_offset_vec(u, -1.0, 28.0, ALONG_EDGE_DEG), (0.0, -28.0))
    # the other angles are unchanged (square, toward the next relay)
    assert np.allclose(side_offset_vec(u, 1.0, 28.0, 0.0), (0.6 * 28.0, 0.8 * 28.0))


def test_t9_106_last_relay_along_edge_point_keeps_its_x(planner_v):
    sp, _plan = planner_v
    key = sorted(sp.roster["relay"])[-1]
    i = sp.grid.i(sp.t0 + 2 * sp.pass_s)
    place = sp.relay_place(i, key)
    for sign in (1.0, -1.0):
        q = sp.relay_side_xy(i, key, sign, 180.0)
        assert abs(q[0] - place[0]) < 1e-9 and abs(q[1] - place[1] - sign * sp.sc.relay_side_m) < 1e-9


def test_t9_105_setting_on_in_mission_yaml(planner_v):
    sp, _plan = planner_v
    assert sp.sc.relay_late_retries == 3


# ----- T9-107: a relieved relay's climb check ignores its own replacement --------------------------
def test_t9_107_column_check_skips_the_named_replacement_only():
    prof = lambda t: min(70.0, 20.0 + 2.5 * t)
    d = _column_drone((0.0, 21.5, 20.0, 0.0, -1.0, 0.0))    # the beside spare, 6 m short of 28 m
    assert d.column_conflict((0.0, 0.0), prof, 22.0) == "spare"
    assert d.column_conflict((0.0, 0.0), prof, 22.0, skip=("spare",)) is None
    assert d.column_conflict((0.0, 0.0), prof, 22.0, skip=("someone_else",)) == "spare"


def test_t9_107_setting_on_in_mission_yaml(planner_v):
    sp, _plan = planner_v
    assert sp.sc.climb_skip_replacement is True


# ---------------------------------------------------------------------------------------------
# T9-109: lane rule "hold" - the plan must never wake a sweeping surveyor's run-time hold
import json  # noqa: E402  (T9-109 tests below)
# ---------------------------------------------------------------------------------------------
def _moving_track(sp, name, i, x0, y0, z, vx, vy, n=9):
    from mission.swap_plan import Track
    dt = sp.grid.dt
    xs = [x0 + vx * dt * (k - n // 2) for k in range(n)]
    ys = [y0 + vy * dt * (k - n // 2) for k in range(n)]
    tr = Track(name, "spare", i - n // 2, xs, ys, [z] * n)
    tr.job_kind = "relay"
    return tr


def test_t9_109_lane_hold_flags_a_slow_spare_ahead_not_a_level_or_passing_one(planner_v):
    sp, plan = planner_v
    assert sp.sc.lane_rule == "hold" and sp.sc.lane_hold_slack_m == 2.0
    g = sp.grid
    i = g.i(sp.t0 + 0.5 * sp.pass_s)
    while abs(sp.ly[i + 1] - sp.ly[i - 1]) / (2 * g.dt) < 8.0:     # (a moment at sweep speed)
        i += 1
    dr = sp.line_dir(i)
    svy = (sp.ly[i + 1] - sp.ly[i - 1]) / (2 * g.dt)
    assert dr in (1, -1) and abs(svy) > 8.0
    lane, lx = sorted(plan.lane_x.items())[0]
    y = sp.ly[i]
    # b009's case: a relay spare in the lane 30 m ahead, going the same way at 3 m/s: closing ~6 m/s
    slow = _moving_track(sp, "R1", i, lx + 5.0, y + dr * 30.0, sp.sc.alt, 0.0, dr * 3.0)
    lh = sp.tracks_lane_hold([slow])
    assert lh is not None and lh[1][0] == "R1" and lh[1][1] == lane and lh[1][4] > 30.0
    # level, at the line's speed (no closing), 35 m ahead: the hold's base 24 m + slack 2 m: clear
    level = _moving_track(sp, "R2", i, lx + 5.0, y + dr * 35.0, sp.sc.alt, 0.0, svy)
    assert sp.tracks_lane_hold([level]) is None
    # behind the surveyor: it moves away from it, never a hold
    behind = _moving_track(sp, "R3", i, lx + 5.0, y - dr * 30.0, sp.sc.alt, 0.0, dr * 3.0)
    assert sp.tracks_lane_hold([behind]) is None
    # head-on but passing 18 m to the side and 27 m above (b009 plan, 480 s): the surveyor's
    # closest-approach filter never sees it, so no hold (no hold in any b009 run there)
    above = _moving_track(sp, "R4", i, lx - 18.0, y + dr * 60.0, sp.sc.alt + 27.0, 0.0, -svy)
    assert sp.tracks_lane_hold([above]) is None
    # a surveyor job's spare is not checked; and the rule off ("strip") checks nothing
    slow.job_kind = "surveyor"
    assert sp.tracks_lane_hold([slow]) is None
    slow.job_kind = "relay"
    keep = sp.sc.lane_rule
    try:
        sp.sc.lane_rule = "strip"
        assert sp.tracks_lane_hold([slow]) is None
    finally:
        sp.sc.lane_rule = keep


def test_t9_109_b009_plan_flags_the_real_incident_not_the_harmless_pass():
    """On the plan b009 flew (rev2_w100b ok_11_45_51), with no slack: spare 23 against lane 0 at
    plan 535-546 s (run 686-713 s: surveyor 0's first hold in every b009 run) is flagged; its
    ride out at 476-488 s (passing 32 m away, no hold in any run) is not."""
    import os
    from mission import swap_plan as spm
    from mission.settings import load_params
    from mission.swaps import apply_inflight_layers
    from mission.tools.t6a_dry_run import kit_manifest
    path = "runs/swap_plans/rev2_w100b/ok_11_45_51.json"
    assert os.path.exists(path)
    cfg = _cfg("inflight")
    cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=4.0, lane_rule="hold", lane_hold_slack_m=0.0,
                        relay_side_angles_deg=[0, 35, 60, 90, -35, -60])
    cfg["geofence"]["v"] = dict(cfg["geofence"]["v"], edge_half_width_m=100)
    apply_inflight_layers(cfg)
    got = []
    orig = spm.SwapPlanner.tracks_lane_hold

    def wrap(self, tracks, collect=None):
        return orig(self, tracks, got if len(tracks) > 30 else collect)
    spm.SwapPlanner.tracks_lane_hold = wrap
    try:
        ver = spm.verify_saved(json.load(open(path)), cfg, load_params(cfg["params_file"]), kit_manifest(24))
    finally:
        spm.SwapPlanner.tracks_lane_hold = orig
    assert ver["lane_hold"]["pass"] is False
    s23 = [t for t, n, lane, d, lim in got if n.endswith("_23") and lane == 0]
    assert any(535.0 <= t <= 546.0 for t in s23), s23
    assert not any(470.0 <= t <= 490.0 for t in s23), s23


# ---------------------------------------------------------------------------------------------
# Review 6 item 1: the replay library (tools/t9loop/replay.py)
# ---------------------------------------------------------------------------------------------
def test_replay_breaches_and_matching(tmp_path):
    import importlib.util
    spec = importlib.util.spec_from_file_location("replay", "tools/t9loop/replay.py")
    rp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rp)
    ev = [
        {"t_common_s": 700.0, "kind": "SAFETY_BREACH", "breaches": [["separation", "d_23", "d_0", 19.9, 700.0]]},
        {"t_common_s": 701.0, "kind": "SAFETY_BREACH", "breaches": [["separation", "d_0", "d_23", 19.8, 701.0]]},
        {"t_common_s": 900.0, "kind": "SAFETY_BREACH", "breaches": [["geofence", "d_18", "outside geofence: x"]]},
        {"t_common_s": 950.0, "kind": "takeoff"},
    ]
    with open(tmp_path / "events.jsonl", "w") as f:
        for e in ev:
            f.write(json.dumps(e) + "\n")
    bl = rp.breaches(str(tmp_path))
    # one per episode (the same pair 1 s later is the same breach), pair sorted, geofence has no 2nd drone
    assert [(b[0], b[1], b[2], b[3]) for b in bl] == [("separation", "d_0", "d_23", 700.0), ("geofence", "d_18", "", 900.0)]
    # the same kind and pair within match_s remains; another pair, kind or a later time does not
    assert rp._match(("separation", "d_0", "d_23", 740.0, 19.9), bl, 60.0)
    assert not rp._match(("separation", "d_0", "d_23", 780.0, 19.9), bl, 60.0)
    assert not rp._match(("separation", "d_0", "d_22", 700.0, 19.9), bl, 60.0)
    assert not rp._match(("geofence", "d_0", "", 700.0, ""), bl, 60.0)
    seed, sets, plain = rp.parse_cmd("python -m mission.tools.t9_dry_run --seed 7 --set a=1 --set 'b=[1, 2]'")
    assert (seed, sets, plain) == (7, ["a=1", "b=[1, 2]"], True)
    assert rp.parse_cmd("x --seed 2 --kill relay:1@middle:3")[2] is False


# ---------------------------------------------------------------------------------------------
# T9-111: a surveyor spare waits ride_slack_s at the corridor exit (the ride's arrival is a step)
# ---------------------------------------------------------------------------------------------
def test_t9_111_spare_waits_at_the_exit_and_the_plan_models_it(planner_v):
    import math
    from mission.mission_plan import start_stop_time
    from mission.pads import track_y
    sp, plan = planner_v
    sc = sp.sc
    assert sc.ride_slack_s == 20.0
    pad = (-368.0, 3.0)
    H = sp.t0 + 2 * sp.pass_s
    L = H - 260.0
    tr, info = sp.spare_surveyor_track("S", 4, pad, L, H, 0.0, 0.0)
    ty = track_y(pad, plan.track_m)
    t_exit = (L + sc.overhead + sc.out_alt / sc.climb + start_stop_time(abs(ty - pad[1]), sc.v, sc.start_a, sc.a)
              + start_stop_time(math.dist((pad[0], ty), (sc.exit_x, ty)), sc.v, sc.start_a, sc.a))
    assert abs(info["ride_t"] - (t_exit + sc.ride_slack_s)) < 1e-6
    # the track hovers at the exit, at out_alt, between t_exit and ride_t
    g = sp.grid
    for t in (t_exit + 1.0, t_exit + 7.0, t_exit + sc.ride_slack_s - 1.0):
        x, y, z = tr.xyz[g.i(t) - tr.i0]
        assert abs(x - sc.exit_x) < 1e-6 and abs(y - ty) < 1e-6 and abs(z - sc.out_alt) < 1e-6
    # off (0): no wait, ride_t 0 (as before T9-111)
    keep = sc.ride_slack_s
    try:
        sc.ride_slack_s = 0.0
        tr0, info0 = sp.spare_surveyor_track("S", 4, pad, L, H, 0.0, 0.0)
        assert info0["ride_t"] == 0.0
        x, y, z = tr0.xyz[g.i(t_exit + 7.0) - tr0.i0]
        assert abs(x - sc.exit_x) > 1.0 or abs(y - ty) > 1.0       # already riding
    finally:
        sc.ride_slack_s = keep


def test_t9_111_saved_schedule_keeps_its_own_ride_slack():
    from mission.swap_plan import schedule_ride_slack
    assert schedule_ride_slack({"jobs": []}) == 0.0                 # made before T9-111: no wait
    assert schedule_ride_slack({"jobs": [], "ride_slack_s": 15}) == 15.0


def test_t9_111_gcs_job_carries_ride_t_on_the_run_clock():
    from mission.agents.swap_gcs import SwapGcs
    g = SwapGcs.__new__(SwapGcs)
    g.shift, g.turns, g.t0s = 100.0, None, {1: 500.0}
    g.schedule = type("S", (), {"t0": 400.0})()
    g.plan = type("P", (), {"sorties": {"timeline": {"pass_s": 60.0}}})()
    j = {"num": 3, "spare": "a", "kind": "surveyor", "pos": 2, "down_t": 600.0, "handover_t": 620.0,
         "launch_t": 400.0, "ride_t": 470.0}
    assert g._job_payload(j)["ride_t"] == 570.0
    j["retime"] = 60.0
    assert g._job_payload(j)["ride_t"] == 630.0
    j.pop("ride_t")
    assert g._job_payload(j)["ride_t"] is None


# ---------------------------------------------------------------------------------------------
# T9-112 (D60 a): measured take-off timings in the planner (swaps only) and the fake autopilot
# ---------------------------------------------------------------------------------------------
def test_t9_112_swaps_take_off_overhead_is_measured_and_the_mission_keeps_its_own():
    from mission.settings import load_params
    from mission.swaps import SwapCfg, apply_inflight_layers
    cfg = apply_inflight_layers(_cfg("inflight"))              # (the T9 layers: out at 47 m)
    params = load_params(cfg["params_file"])
    sc = SwapCfg(cfg, params)
    assert cfg["mission"]["takeoff_overhead_s"] == 8           # the swap-free mission: unchanged
    # (measured at the climb rate of then, mission.climb_mps 2.5; D64 a raised T9's to 5 m/s)
    assert abs(sc.overhead + sc.out_alt / float(cfg["mission"]["climb_mps"]) - 30.0) < 0.05    # the kit's p90 to the top
    cfg2 = _cfg("inflight")
    cfg2["swaps"] = dict(cfg2["swaps"], takeoff_overhead_s=None)
    assert SwapCfg(cfg2, params).overhead == 8.0               # none (an old schedule): the mission's


def test_t9_112_fake_drone_waits_on_the_ground_before_it_climbs():
    import time as _t
    from mission.tools.t5_dry_run import FakeFleet
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = _cfg("inflight")
    assert cfg["fake_drone"]["takeoff_spinup_s"] == 4.2
    cfg["fake_drone"] = dict(cfg["fake_drone"], takeoff_spinup_s=2.0)
    fleet = FakeFleet(kit_manifest(1), cfg, 20.0)
    d = fleet.drone(fleet.names[0])
    d.set_guided()
    d.arm()
    t0 = fleet.clock()
    import threading
    th = threading.Thread(target=d.takeoff, args=(10.0,), daemon=True)
    th.start()
    _t.sleep(1.5 / 20.0)                                        # 1.5 sim s in: still on the ground
    assert d.telemetry().z < 0.5
    th.join(timeout=5.0)
    assert d.telemetry().z > 9.0 and fleet.clock() - t0 >= 2.0


def test_t9_113_fake_drone_wait_disarmed_times_out():
    from mission.tools.t5_dry_run import FakeFleet
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = _cfg("inflight")
    fleet = FakeFleet(kit_manifest(1), cfg, 50.0)
    d = fleet.drone(fleet.names[0])
    d.set_guided()
    d.arm()                                        # armed, never landed: never disarms by itself
    r = d.wait_disarmed(timeout_s=2.0)
    assert not r.ok and "not disarmed" in str(r)


def test_review6_rule_switches_default_on_and_switch_off():
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    from mission.settings import load_params
    from mission.swaps import SwapCfg
    cfg = _cfg("inflight")
    sc = SwapCfg(cfg, load_params(cfg["params_file"]))
    assert sc.rule_out_queue and sc.rule_home_queue                  # as before by default
    d = SwapDrone.__new__(SwapDrone)
    d.sc = SimpleNamespace(rule_out_queue=False, rule_home_queue=False)
    assert SwapDrone.out_queue_ahead(d, 0.0) is None                  # off: never waits in a queue
    assert SwapDrone.home_queue_ahead(d, 0.0) is None


def test_t9_115_formation_window_reason_ranks_as_not_ready():
    """T9-115 (diagnostics): a spare that must launch inside the formation's take-off window gets
    its own reason (was "not ready (-inf > 259)") and ranks like "not ready" in nearest_miss."""
    from mission.swap_plan import nearest_miss
    fw = "spare ardupilot_iris_gimbal_21 launch 259 s before the formation's take-offs end (300 s)"
    assert nearest_miss(["relay side point outside the fence", fw]) == fw
    assert nearest_miss([fw, "relay spare late"]) == "relay spare late"
    assert nearest_miss([fw, "spare x not ready (5 > 3)"]) in (fw, "spare x not ready (5 > 3)")


def test_t9_117_no_descent_onto_a_pad_another_drone_sits_on():
    """T9-117 (replay r002 b005_s7, 1,521 s, 1.83 m): drone 22 came down onto pad (-368, -9) while
    drone 9 sat on it for its battery swap (state swapping, z 0.2, its last report 0.5 s old - or
    older: a drone on the ground is assumed still there). Off pad, high up, or switched off: no wait."""
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    d = SwapDrone.__new__(SwapDrone)
    d.sc = SimpleNamespace(r_safe=20.0, depart_block_m=24.0, land_s=3.0,
                           rule_pad_occupied=True, pad_occupied_m=3.0, low_z=21.0)
    d.mcfg = {"recall_descent_mps": 3.0}
    d.clock = lambda: 1497.0
    d.name, d.lost, d.home_pad = "ardupilot_iris_gimbal_22", set(), (-368.0, -9.0)
    d.column_conflict = lambda xy, prof, T: None
    box = {}
    d.table = SimpleNamespace(names=lambda: ["ardupilot_iris_gimbal_9"], get=lambda n: box["e"])
    box["e"] = SimpleNamespace(recv_t=1496.5, state="swapping", x=-368.01, y=-9.0, z=0.19)
    assert d.descent_busy(74.0) == "ardupilot_iris_gimbal_9"
    box["e"] = SimpleNamespace(recv_t=1400.0, state="landed", x=-368.0, y=-9.0, z=0.0)     # old report: still there
    assert d.descent_busy(74.0) == "ardupilot_iris_gimbal_9"
    box["e"] = SimpleNamespace(recv_t=1496.5, state="swapping", x=-356.0, y=-9.0, z=0.2)   # next pad, 12 m away
    assert d.descent_busy(74.0) is None
    box["e"] = SimpleNamespace(recv_t=1496.5, state="taking_off", x=-368.0, y=-9.0, z=30.0)  # climbed out (above 50 m: not departing)
    assert d.pad_occupant(d.home_pad) is None
    box["e"] = SimpleNamespace(recv_t=1496.5, state="swapping", x=-368.01, y=-9.0, z=0.19)
    d.lost = {"ardupilot_iris_gimbal_9"}
    assert d.pad_occupant(d.home_pad) is None                                            # (lost drones: not counted)
    d.lost = set()
    d.sc.rule_pad_occupied = False                                                       # switch off = as before
    assert d.descent_busy(74.0) is None


def test_t9_117_pad_occupied_switch_in_config():
    from mission.settings import load_params
    from mission.swaps import SwapCfg
    cfg = _cfg("inflight")
    params = load_params(cfg["params_file"])
    sc = SwapCfg(cfg, params)
    assert sc.rule_pad_occupied is True and sc.pad_occupied_m == 3.0
    cfg["swaps"]["rules"] = dict(cfg["swaps"].get("rules") or {}, pad_occupied=False)
    assert SwapCfg(cfg, params).rule_pad_occupied is False


def test_t9_119_replay_limit_time(tmp_path, monkeypatch):
    """T9-119 (replay r003): a quick replay case's time limit = run_start + max_sim_s; breaches after
    it are shutdown leftovers (waiting landers leave their loops when the run is stopped)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("replay", "tools/t9loop/replay.py")
    rp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rp)
    (tmp_path / "tools" / "t9loop" / "batches").mkdir(parents=True)
    (tmp_path / "tools" / "t9loop" / "batches" / "rX.yaml").write_text(
        "name: rX\nruns:\n- {label: c1, seed: 1, max_sim_s: 1409}\n- {label: c2, seed: 2}\n")
    run = tmp_path / "run"
    run.mkdir()
    (run / "events.jsonl").write_text(json.dumps({"t_common_s": 100.5, "kind": "run_start"}) + "\n")
    monkeypatch.setattr(rp, "REPO", str(tmp_path))
    assert rp._limit_t("rX", "c1", str(run)) == pytest.approx(1509.5)
    assert rp._limit_t("rX", "c2", str(run)) is None          # flown to its end: no limit
    assert rp._limit_t("rY", "c1", str(run)) is None          # no batch file: no limit


# ----- T9-121: no endless wait for a drone our move never brings closer -------------------------
def test_t9_121_two_hovering_landers_do_not_wait_for_each_other():
    """b010 s1 (drones 13 and 7): two landers hover at 74 m over pads 24.7 m apart; the agents'
    limit is R_SAFE + 1 m buffer + 4 m = 25 m. Descending straight down only moves away from the
    other, so it is no reason to wait (it was: each waited for the other to the end of the run)."""
    prof = lambda t: max(0.0, 74.0 - 3.0 * t)
    d = _column_drone((-6.0, -24.0, 74.0, 0.0, 0.0, 0.0))    # 24.7 m away, level, hovering
    d.sc.r_safe = 21.0
    assert d.column_conflict((0.0, 0.0), prof, 28.0) is None
    d.sc.column_no_closer_eps_m = 0.0                         # switch off = the old rule: waits
    assert d.column_conflict((0.0, 0.0), prof, 28.0) == "spare"


def test_t9_121_still_waits_for_a_drone_that_comes_closer():
    prof = lambda t: max(0.0, 74.0 - 3.0 * t)
    d = _column_drone((-6.0, -24.0, 74.0, 0.0, 2.0, 0.0))     # 24.7 m away, flying toward our column
    d.sc.r_safe = 21.0
    assert d.column_conflict((0.0, 0.0), prof, 28.0) == "spare"
    d = _column_drone((0.0, -10.0, 30.0, 0.0, 0.0, 0.0))      # hovering 10 m beside our column at 30 m
    assert d.column_conflict((0.0, 0.0), prof, 28.0) == "spare"   # (we come down past it: closer)


# ----- T9-122: a spare recalled while riding out rides home to the corridor exit ------------------
def test_t9_122_recalled_rider_rides_home_to_the_corridor_exit():
    """b010 s3: spare 14 was recalled at (138, 99) riding out and hovered there, out of radio
    range; the landing trickle waited for it for the rest of the run. Now it rides the home
    reference to the corridor exit (x = corridor_x) at its own height and waits there."""
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    from mission.mission_plan import plan_mission
    from mission.settings import load_params
    from mission.swaps import Line, SwapCfg
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = _cfg("inflight")
    params = load_params(cfg["params_file"])
    plan = plan_mission(cfg, params, kit_manifest(14))
    sc = SwapCfg(cfg, params)
    assert sc.recall_ride_home is True
    d = SwapDrone.__new__(SwapDrone)
    d.sc, d.line, d.name = sc, Line(plan, 400.0, horizon_s=1200.0), "spare"
    st = dict(t=1906.0, x=138.0, y=99.0)
    d.clock = lambda: st["t"]
    d.poll = lambda: None
    d.stop_event = SimpleNamespace(is_set=lambda: False)
    d.drone = SimpleNamespace(motion=SimpleNamespace(rate_hz=10.0),
                              telemetry=lambda: SimpleNamespace(x=st["x"], y=st["y"], z=47.0, vx=0.0, vy=0.0))
    d.log = SimpleNamespace(event=lambda *a, **k: None)
    d.home_queue_ahead = lambda now, paused=False: None   # (alone in the sky: nobody ahead, D63 home queue)

    def send(x, y, z, velocity=None):
        st["x"], st["y"] = x, y                 # (the fake flies exactly where it is sent)
        assert math.hypot(velocity[0], velocity[1]) <= 10.0
        assert z == 47.0
        return True
    d.send_checked = send

    def tick(rate):
        st["t"] += 1.0 / rate
        assert st["t"] < 1906.0 + 600.0, "the ride home did not finish"
    d._sleep_tick = tick
    d._recall_ride_home(47.0)
    assert st["x"] == pytest.approx(sc.exit_x, abs=1.5)
    assert abs(st["y"]) <= sc.home_exit_y + 1.0


# ----- T9-125: the recalled spare's ride home on a STOPPED line, from any part of the ride out ------
def _recall_stub(x, y, horizon_s=4000.0, all_phases=True):
    """A SwapDrone for _recall_ride_home on the run's real Line (horizon 4,000 s as in the runs:
    it keeps moving after the RECALL). Returns (drone, state dict, cfg, track list)."""
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    from mission.mission_plan import plan_mission
    from mission.settings import load_params
    from mission.swaps import Line, SwapCfg
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = _cfg("inflight")
    params = load_params(cfg["params_file"])
    plan = plan_mission(cfg, params, kit_manifest(14))
    sc = SwapCfg(cfg, params)
    sc.recall_home_all_phases = all_phases
    d = SwapDrone.__new__(SwapDrone)
    d.sc, d.line, d.name = sc, Line(plan, 400.0, horizon_s=horizon_s), "spare"
    st = dict(t=1906.0, x=x, y=y)
    track = []
    d.clock = lambda: st["t"]
    d.poll = lambda: None
    d.stop_event = SimpleNamespace(is_set=lambda: False)
    d.drone = SimpleNamespace(motion=SimpleNamespace(rate_hz=10.0),
                              telemetry=lambda: SimpleNamespace(x=st["x"], y=st["y"], z=47.0, vx=0.0, vy=0.0))
    d.log = SimpleNamespace(event=lambda *a, **k: None)
    d.home_queue_ahead = lambda now, paused=False: None   # (alone in the sky: nobody ahead, D63 home queue)

    def send(x, y, z, velocity=None):
        st["x"], st["y"] = x, y
        track.append((x, y))
        assert math.hypot(velocity[0], velocity[1]) <= 10.0
        return True
    d.send_checked = send

    def tick(rate):
        st["t"] += 1.0 / rate
        assert st["t"] < 1906.0 + 600.0, "the ride home did not finish"
    d._sleep_tick = tick
    return d, st, sc, track


def test_t9_125_ride_home_ignores_the_stopped_lines_phantom_motion():
    """b012 s8: spare 14 at (138, 125) waiting over its lane when the RECALL came. The run's Line
    goes on to 4,000 s; the home reference must keep our own y (no +-160 m swings) and end at
    the corridor exit within the home band."""
    d, st, sc, track = _recall_stub(138.0, 125.0)
    d._recall_ride_home(47.0)
    assert st["x"] == pytest.approx(sc.exit_x, abs=1.5)
    assert abs(st["y"]) <= sc.home_exit_y + 1.0
    # never further from the middle than where we started (no swings with the phantom line)
    assert max(abs(y) for _, y in track) <= 125.0 + 2.0


def test_t9_125_recalled_at_the_corridor_mouth_waits_there():
    """b012 s9: spare 2 recalled at (-250, 12), just out of the corridor, west of where the rider
    locks on: it followed the phantom line for 35 min. Now it waits where it is."""
    d, st, sc, track = _recall_stub(-250.0, 12.0)
    d._recall_ride_home(47.0)
    assert (st["x"], st["y"]) == (-250.0, 12.0)
    assert track == []
    assert sc.recall_home_all_phases is True       # (default on)


def _trickle_gcs(monkeypatch, keep=True):
    """A SwapGcs with just enough for begin_trickle (b012 s8 layout): A and B sweep (in the
    trickle), C is riding home to its booked pad P2, D is parked on P3."""
    from types import SimpleNamespace
    import mission.agents.sortie_gcs as sg
    from mission.agents.swap_gcs import SwapGcs

    def base(self, up, now):
        self._trickle = list(up)
    monkeypatch.setattr(sg.SortieGcs, "begin_trickle", base)
    g = SwapGcs.__new__(SwapGcs)
    g.sc = SimpleNamespace(trickle_keeps_booked_pads=keep)
    g.drones = ["A", "B", "C", "D"]
    states = {"A": "waiting_home", "B": "waiting_home", "C": "riding_home", "D": "ready"}
    g.st = lambda n: states[n]
    g.alive = lambda names: list(names)
    g.pad_now = {"A": (-356.0, 15.0), "B": (-362.0, 15.0), "C": (-356.0, 9.0), "D": (-368.0, 9.0)}
    g.home_pad, g.name = {}, "GCS"
    g.log = SimpleNamespace(event=lambda *a, **k: None)
    return g


def test_t9_125b_trickle_never_gives_out_a_pad_booked_by_a_drone_on_its_way_home(monkeypatch):
    """b012 s8: the trickle gave pad (-356, 9) to spare 14 while drone 10, riding home, had it
    booked; both landed on it (s3/s4/s9: 1.9 m)."""
    g = _trickle_gcs(monkeypatch)
    g.begin_trickle(["A", "B"], 1956.0)
    got = {g.home_pad["A"], g.home_pad["B"]}
    assert (-356.0, 9.0) not in got and (-368.0, 9.0) not in got
    assert got == {(-356.0, 15.0), (-362.0, 15.0)}
    g = _trickle_gcs(monkeypatch, keep=False)          # the old rule handed C's pad out
    g.begin_trickle(["A", "B"], 1956.0)
    assert (-356.0, 9.0) in {g.home_pad["A"], g.home_pad["B"]}


# ----- T9-126: a later job's battery deadline waits for the earlier job at the same position -------
def test_t9_126_later_job_does_not_degrade_the_drone_an_earlier_job_relieves():
    """b012 (all 12 runs): job 26 (lane 8, relieves drone 4) computed its battery deadline from
    drone 3, the holder while job 13 (4 relieving 3) was still on its way, and sent drone 3 home
    ~50 s early: lane 8 empty for 41-44 s. Job 26 must have no deadline until job 13 hands over."""
    from types import SimpleNamespace
    from mission.agents.swap_gcs import SwapGcs
    g = SwapGcs.__new__(SwapGcs)
    g.sc = SimpleNamespace(degrade_in_turn=True, cap_s=1080.0, degrade_margin_s=10.0)
    g.shift = 214.0
    g.lanes = {8: "d3"}
    g.relays = {}
    g.real_takeoff = {"d3": 475.0, "d4": 1122.0}
    j13 = dict(num=13, kind="surveyor", pos=8, status="sent", handover_t=1124.4, land_t=1291.5,
               tired_takeoff_t=260.9)
    j26 = dict(num=26, kind="surveyor", pos=8, status="planned", handover_t=1756.4, land_t=1930.3,
               tired_takeoff_t=908.2)
    g.jobs = [j13, j26]
    assert g.hard_leave_t(j26) == math.inf                  # not its turn yet
    assert g.hard_leave_t(j13) == pytest.approx(475.0 + 1080.0 - 167.1 - 10.0, abs=0.1)
    g.sc.degrade_in_turn = False                             # the old rule: drone 3's clock
    assert g.hard_leave_t(j26) == pytest.approx(475.0 + 1080.0 - 173.9 - 10.0, abs=0.1)
    g.sc.degrade_in_turn = True
    j13["status"] = "handed"                                 # 4 holds lane 8 now: j26 counts
    g.lanes = {8: "d4"}
    assert g.hard_leave_t(j26) == pytest.approx(1122.0 + 1080.0 - 173.9 - 10.0, abs=0.1)


# ----- T9-123: a lander checks its descent again right after its pad claim ---------------------------
def _lander_stub(busy_seq, recheck=True):
    """A SwapDrone with just enough for land_low_rule: descent_busy answers from busy_seq (one answer
    per call, the last repeats); the claim is recorded; the descent itself ends the test."""
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    d = SwapDrone.__new__(SwapDrone)
    d.sc = SimpleNamespace(rule_recheck_after_claim=recheck, low_z=21.0)
    d.mcfg = {"queue_speed_mps": 3.0, "queue_accel_mps2": 1.0, "recall_descent_mps": 3.0,
              "recall_descent_accel_mps2": 1.0}
    d.fcfg = {"land_align_tolerance_m": 0.5}
    d.plan = SimpleNamespace(land_from_m=3.0)
    d.name, d.home_pad, d.extra = "ardupilot_iris_gimbal_2", (-356.0, 9.0), {}
    d.stop_event = SimpleNamespace(is_set=lambda: False)
    d.clock = lambda: 1600.0
    d.poll = lambda: None
    d.drone = SimpleNamespace(motion=SimpleNamespace(rate_hz=10.0))
    d._sleep_tick = lambda rate: None
    d.send_checked = lambda *a, **k: True
    d.fly_path = lambda *a, **k: None
    rec = SimpleNamespace(calls=[], states=[], events=[])
    d.log = SimpleNamespace(event=lambda t, kind, **k: rec.events.append(kind))
    seq = list(busy_seq)

    def busy(z0):
        rec.calls.append("check")
        return seq.pop(0) if len(seq) > 1 else seq[0]
    d.descent_busy = busy

    def claim(pad):
        rec.calls.append("claim")
        d.extra["claim"] = 1600.0
        return True
    d.claim_takeoff = claim

    class Down(Exception):
        pass

    def state(s, **k):
        rec.states.append(s)
        if s == "landing":
            rec.calls.append("landing")
            raise Down()
    d.set_state = state
    return d, rec, Down


def test_t9_123_descent_is_checked_again_after_the_claim():
    """b011 s5 (1,586-1,615 s): drone 2's claim waited for drone 1 climbing from the pad 12 m away;
    the descent began at once after it, onto drone 1 now setting off at 47 m under it (both held
    for ever). Now: the check right after the claim says "drone 1 departing" -> withdraw the claim,
    wait over the pad, claim again; the descent starts only after a check that passes AFTER a claim."""
    one = "ardupilot_iris_gimbal_1"
    d, rec, Down = _lander_stub([None, one, one, None, None])
    with pytest.raises(Down):
        d.land_low_rule(74.0)
    assert rec.calls == ["check", "claim", "check", "check", "check", "claim", "check", "landing"]
    assert "descent_recheck_wait" in rec.events and "approach_wait" in rec.events


def test_t9_123_off_switch_descends_after_the_claim_as_before():
    d, rec, Down = _lander_stub([None, "ardupilot_iris_gimbal_1"], recheck=False)
    with pytest.raises(Down):
        d.land_low_rule(74.0)
    assert rec.calls == ["check", "claim", "landing"]


def test_t9_123_switch_in_config():
    from mission.settings import load_params
    from mission.swaps import SwapCfg
    cfg = _cfg("inflight")
    params = load_params(cfg["params_file"])
    assert SwapCfg(cfg, params).rule_recheck_after_claim is True
    cfg["swaps"]["rules"] = dict(cfg["swaps"].get("rules") or {}, recheck_after_claim=False)
    assert SwapCfg(cfg, params).rule_recheck_after_claim is False


# ----- T9-127: a yielder at the top height steps DOWN out of the tie (b014 home-corridor deadlock) -----
def test_t9_127_a_yielder_at_the_top_height_steps_down():
    """b014 s2/s4/s5/s7/s8: relay 14 and surveyor 16 held for each other at 74 m (= z_max - 6) in the
    home corridor for 2,500 s: no room to climb. Now the yielder descends, slowly, its column checked."""
    from mission.agents.flight import MissionDrone
    s = _yield_stub()
    s.cfg = dict(s.cfg, geofence=dict(s.cfg.get("geofence", {}), z_max=51.0))   # top = 45 m = our height
    rate = MissionDrone.yield_climb_rate(s, 200.0, 45.0)
    assert rate is not None and -s.mcfg["yield_climb_mps"] <= rate < 0.0
    s.mcfg = dict(s.mcfg, yield_descend_m=None)                    # switched off: the old deadlock
    assert MissionDrone.yield_climb_rate(s, 200.0, 45.0) is None


def test_t9_127_no_step_down_onto_a_drone_below():
    from mission.agents.flight import MissionDrone
    s = _yield_stub(third=(-358.4, 18.0, 36.0))                    # 8 m off our column, 9 m below
    s.cfg = dict(s.cfg, geofence=dict(s.cfg.get("geofence", {}), z_max=51.0))
    assert MissionDrone.yield_climb_rate(s, 200.0, 45.0) is None


# ----- T9-161: a yielder that has stepped keeps that height and keeps giving way ---------------------
def test_t9_161_a_stepped_yielder_keeps_its_height_and_its_yield():
    """b020 s5/s9: surveyor 16 stepped down 74 -> 63 m for relay 14, its hold ended (bigger gap), the
    give-way ended with it and its route climbed it straight back into the tie (every ~16 s, 40 min).
    Now: after a step, with the hold over, it keeps the height reached and still says it gives way."""
    from mission.agents.flight import MissionDrone
    s = _yield_stub()
    s.mcfg = dict(s.mcfg, yield_keep_s=90.0, yield_keep_m=4.0)   # (T9-162: off by default; the rule itself)
    other = s._mutual_yield
    MissionDrone.yield_keep_start(s, 200.0, tt_z=40.0)
    s._hold, s._mutual_yield = None, None                # (the bigger gap ended the hold and the yield)
    s.extra["yield_to"] = s.extra["hold"] = None
    assert MissionDrone.yield_keep(s, 201.0, False) == 40.0
    assert s.extra["yield_to"] == other and s.extra["hold"] == other and s._mutual_yield == other
    assert s._mutual_yield_t == 155.0                     # (a new hold for it steps on at once)


def test_t9_161_the_keep_ends_when_the_other_is_clear_or_after_the_limit():
    from mission.agents.flight import MissionDrone
    from mission.tests.test_t7r2_agents import hear
    s = _yield_stub()
    s.mcfg = dict(s.mcfg, yield_keep_s=90.0, yield_keep_m=4.0)   # (T9-162: off by default; the rule itself)
    other = s._mutual_yield
    MissionDrone.yield_keep_start(s, 200.0, tt_z=40.0)
    assert MissionDrone.yield_keep(s, 200.0 + s.mcfg["yield_keep_s"] + 1.0, False) is None   # time limit
    assert "yield_keep_end" in s.events and s._yield_keep is None
    MissionDrone.yield_keep_start(s, 300.0, tt_z=40.0)
    hear(s.table, other, "outbound", 300.0, role="surveyor", x=-358.4, y=-40.0, z=45.0)       # 50 m away
    assert MissionDrone.yield_keep(s, 300.1, False) is None


def test_t9_161_off_switch():
    from mission.agents.flight import MissionDrone
    s = _yield_stub()
    s.mcfg = dict(s.mcfg, yield_keep_s=None)
    MissionDrone.yield_keep_start(s, 200.0, tt_z=40.0)
    assert MissionDrone.yield_keep(s, 201.0, False) is None


def test_t9_162_yield_keep_is_off_by_default():
    """T9-162: b021 (b020's seeds with T9-161 on) landed everyone in 2 of 12 runs, b020 in 8 of 12 - the
    kept yielder froze a lander whose wait froze the drone it yielded to. The default is off again."""
    from mission.agents.flight import MissionDrone
    s = _yield_stub()
    assert s.mcfg.get("yield_keep_s") is None
    MissionDrone.yield_keep_start(s, 200.0, tt_z=40.0)
    assert MissionDrone.yield_keep(s, 201.0, False) is None


# ----- T9-130: the trickle sends spares out of the GCS's direct reach home farthest first -------------
def test_t9_130_trickle_sends_far_spares_first():
    """b014 s6: 17 (~120 m) was 14's (~137 m) only link; nearest first cut 14 off before its GRANT."""
    from types import SimpleNamespace
    from mission.agents.swap_gcs import SwapGcs
    g = SwapGcs.__new__(SwapGcs)
    g.sc = SimpleNamespace(trickle_far_first=True, trickle_far_margin_m=10.0)
    g.params = {"R_COMM": 100.0, "R_SAFE": 20.0}
    g.plan = SimpleNamespace(gcs_xyz=(-362.0, 0.0, 0.0))
    g.drones, g.lost = ["s2", "s16", "s17", "s14", "w0", "r0"], set()
    g.lanes, g.relays = {0: "w0"}, {0: "r0"}
    pos = {"s2": (-341.0, 12.0), "s16": (-282.0, 40.0), "s17": (-252.0, 50.0), "s14": (-235.0, 65.0),
           "w0": (0.0, -229.0), "r0": (-325.0, -39.0)}
    g.table = SimpleNamespace(get=lambda n: SimpleNamespace(x=pos[n][0], y=pos[n][1]))
    order = g.landing_order()
    assert order[:2] == ["s14", "s17"]                 # beyond 90 m: farthest first
    assert order[2:4] == ["s2", "s16"]                 # in direct reach: nearest first (as before)
    assert order[-2:] == ["w0", "r0"]
    g.sc.trickle_far_first = False                     # the old order: nearest first
    assert g.landing_order()[:4] == ["s2", "s16", "s17", "s14"]


# ----- T9-128 / T9-129: a spare recalled beside its worker / after its handover ---------------------
def _recalled_spare(took_over=None, beside=True, lane=True):
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    d = SwapDrone.__new__(SwapDrone)
    d.sc = SimpleNamespace(recall_home_beside=beside, recall_lane_holder=lane)
    d.plan = SimpleNamespace(out_alt=47.0, alt=20.0)
    d.mcfg = {"climb_mps": 2.5}
    d.name, d.took_over, d.stop_after, d.mission_over = "spare", took_over, 1907.0, False
    rec = SimpleNamespace(calls=[], states=[])
    d.clock = lambda: 1906.5
    d.poll = lambda: None
    d.stop_event = SimpleNamespace(is_set=lambda: False)
    d.drone = SimpleNamespace(motion=SimpleNamespace(rate_hz=10.0),
                              telemetry=lambda: SimpleNamespace(x=50.0, y=110.0, z=20.0, vx=0.0, vy=0.0))
    d.log = SimpleNamespace(event=lambda *a, **k: None)
    d.home_queue_ahead = lambda now, paused=False: None   # (alone in the sky: nobody ahead, D63 home queue)
    d.gov = SimpleNamespace(finish=lambda: None)
    d.step = lambda *a: None
    d.set_state = lambda s: rec.states.append(s)
    d.vertical = lambda z, v, **k: rec.calls.append(("vertical", z))
    d.fly_path = lambda pts, z, *a, **k: rec.calls.append(("fly", tuple(pts[-1]), z))
    d._recall_ride_home = lambda z: rec.calls.append(("ride_home", z))
    d.y_stop = lambda: -229.14
    d.rider, d.state = None, "in_place"
    return d, rec


def test_t9_128_spare_in_place_at_the_recall_rides_home():
    """b014 s3: spare 2 in place at (50, 110) when the RECALL came; the line stopped at y = -229."""
    d, rec = _recalled_spare()
    assert d._surveyor_wait_takeover({"num": 24}) == "recalled"
    assert rec.calls == [("vertical", 47.0), ("ride_home", 47.0)]
    assert rec.states[-1] == "waiting_home"
    d, rec = _recalled_spare(beside=False)             # switched off: hovers where it is (old)
    assert d._surveyor_wait_takeover({"num": 24}) == "recalled"
    assert rec.calls == []


def test_t9_129_lane_holder_recalled_on_its_ride_goes_to_its_lane():
    """b014 s1/s3/s10/s12: the early handover sent lane 5's drone home; the spare (handover received)
    was still riding out at the RECALL. It must fill its lane at the line's stop, at sweep height."""
    d, rec = _recalled_spare(took_over={"num": 24, "frm": "d10"})
    d._recall_to_lane(55.34, 47.0)
    assert rec.calls == [("fly", (55.34, -229.14), 47.0), ("vertical", 20.0)]
    assert rec.states[-1] == "waiting_home"


def test_t9_128_130_switches_default_on():
    from mission.settings import load_params
    from mission.swaps import SwapCfg
    cfg = _cfg("inflight")
    sc = SwapCfg(cfg, load_params(cfg["params_file"]))
    assert sc.recall_home_beside and sc.recall_lane_holder and sc.trickle_far_first


# ----- T9-132: the governor's 3D cap also holds right after a re-anchor / fresh start ---------------
def test_t9_132_reanchor_keeps_3d_command_at_10():
    """b015 s3: a spare coming down at 3 m/s beside its worker was re-anchored at 9.77 m/s
    horizontally; the next send (dt = 0) went out at 10.22 m/s in 3D."""
    from types import SimpleNamespace
    from mission.fleet import SpeedGovernor
    t = SimpleNamespace(x=0.0, y=0.0, z=40.0, vx=0.0, vy=-9.77, vz=-3.0, speed=9.77)
    sent = []
    clock = SimpleNamespace(t=100.0)
    drone = SimpleNamespace(telemetry=lambda: t,
                            send_target=lambda *a, **k: sent.append(k["velocity"]) or SimpleNamespace(ok=True))
    g = SpeedGovernor(drone, lambda: clock.t, 10.0, 2.5, 3.0, 2.5, 1.0, 1.0, limit_3d_mps=10.0)
    g.send(0.0, -9.77, 37.0, velocity=(0.0, -9.77, -3.0))            # fresh start from telemetry
    assert math.sqrt(sum(c * c for c in sent[-1])) <= 10.0 + 1e-9
    g.u = [0.0, -10.0, -3.0]                                         # as after a step at the ceiling
    t.vy = -10.0
    g.reanchor()
    g.send(0.0, -10.0, 37.0, velocity=(0.0, -10.0, -3.0))             # dt = 0 after the re-anchor
    assert math.sqrt(sum(c * c for c in sent[-1])) <= 10.0 + 1e-9
    assert g.stats["max_cmd_3d_mps"] <= 10.0 + 1e-9


# ----- T9-131: no lift-off and no flying on to the corridor exit after the RECALL ---------------------
def _job_spare(stop_after=None, mission_over=False, switch=True):
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    d = SwapDrone.__new__(SwapDrone)
    d.sc = SimpleNamespace(recall_no_late_launch=switch, overhead=4.0, out_alt=47.0, climb=2.5)
    d.job = {"num": 26}
    d.pad = (-356.0, 9.0)
    d.name, d.stop_after, d.mission_over = "s2", stop_after, mission_over
    rec = SimpleNamespace(states=[], roles=[], events=[], guarded=0)
    d.clock = lambda: 1906.5
    d.poll = lambda: None
    d.wait_tick = lambda: None
    d.stop_event = SimpleNamespace(is_set=lambda: False)
    d.log = SimpleNamespace(event=lambda t, kind, **k: rec.events.append(kind))
    d.column_conflict = lambda *a: None
    d.pad_low_busy = lambda *a, **k: None
    d.extra = {}
    d.claim_takeoff = lambda: True
    d._guarded_takeoff = lambda: setattr(rec, "guarded", rec.guarded + 1)
    d.set_state = lambda s: rec.states.append(s)
    d.set_role = lambda r, i: rec.roles.append((r, i))
    return d, rec


def test_t9_131_no_takeoff_after_the_recall():
    """b015 s11: spare 14 waited to lift off at 1902 s, the RECALL came at 1906 s, it still took off."""
    d, rec = _job_spare(stop_after=1907.0)
    assert d.take_off() == "grounded"
    assert rec.guarded == 0 and "takeoff_cancelled" in rec.events
    assert d._grounded() == "grounded" and rec.states[-1] == "ready" and rec.roles[-1] == ("spare", None)
    d, rec = _job_spare(stop_after=None)                 # no RECALL: lifts off as before
    d.take_off()
    assert rec.guarded == 1
    d, rec = _job_spare(stop_after=1907.0, switch=False)  # switched off: the old behaviour
    d.take_off()
    assert rec.guarded == 1


def test_t9_131_corridor_leg_stops_at_the_recall():
    """b015 s11: spare 2 flew on along the corridor after the RECALL and held 25 m behind spare 16
    waiting at the exit for the rest of the run. With path_abort set the leg ends at once."""
    from types import SimpleNamespace
    from mission.agents.flight import MissionDrone
    d = MissionDrone.__new__(MissionDrone)
    t = SimpleNamespace(x=-300.0, y=12.0, z=47.0, vx=0.0, vy=0.0, vz=0.0)
    calls = []
    d.drone = SimpleNamespace(telemetry=lambda: t, motion=SimpleNamespace(rate_hz=10.0, smoothing_s=1.0))
    d.stop_event = SimpleNamespace(is_set=lambda: False)
    d.poll = lambda: None
    d.clock = lambda: 1906.5
    d.mcfg = {"lateral_accel_mps2": 2.0}
    d.gov = SimpleNamespace(finish=lambda: calls.append("finish"), brake=lambda: calls.append("brake"))
    d.step = lambda r: None
    d._sleep_tick = lambda r: None
    d.path_abort = lambda: True
    assert d._fly_path_inner([(-250.0, 12.0)], 47.0, None, 9.0, 2.5, None) is None
    assert calls == ["finish"]                          # already at rest: no braking needed
    t.vx = 9.0                                          # moving: brake first (until slow), then finish
    speeds = iter([9.0, 6.0, 3.0, 0.2])
    d.step = lambda r: setattr(t, "vx", next(speeds, 0.0)) if r == "brake" else None
    d.gov = SimpleNamespace(finish=lambda: calls.append("finish") or "finish",
                            brake=lambda: calls.append("brake") or "brake")
    calls.clear()
    d._fly_path_inner([(-250.0, 12.0)], 47.0, None, 9.0, 2.5, None)
    assert calls[-1] == "finish" and calls.count("brake") >= 2


def test_t9_131_switch_default_on():
    from mission.settings import load_params
    from mission.swaps import SwapCfg
    cfg = _cfg("inflight")
    sc = SwapCfg(cfg, load_params(cfg["params_file"]))
    assert sc.recall_no_late_launch and sc.trickle_full_grid


# ----- T9-133: the trickle's free pads come from the whole grid --------------------------------------
def test_t9_133_trickle_pads_unique_when_bookings_share_a_pad(monkeypatch):
    """b015 s9: two drones booked on one pad left fewer distinct pads than drones; 17 got no pad and
    others kept stale ones (0 and 2 both on (-356, -15))."""
    from types import SimpleNamespace
    g = _trickle_gcs(monkeypatch)
    g.sc.trickle_full_grid = True
    g.drones = ["A", "B", "C", "D"]
    # A and B are both booked on one pad; the 4-pad grid has (-368, 15) that nobody is booked on
    g.pad_now = {"A": (-356.0, 15.0), "B": (-356.0, 15.0), "C": (-356.0, 9.0), "D": (-368.0, 9.0)}
    g.plan = SimpleNamespace(spawn_pads={"A": (-356.0, 15.0), "B": (-362.0, 15.0), "C": (-356.0, 9.0),
                                         "D": (-368.0, 9.0)})
    g.begin_trickle(["A", "B"], 1956.0)
    got = [g.home_pad["A"], g.home_pad["B"]]
    assert len(set(got)) == 2 and (-356.0, 9.0) not in got and (-368.0, 9.0) not in got
    g = _trickle_gcs(monkeypatch)                     # switched off: B gets no pad (old bug)
    g.pad_now = {"A": (-356.0, 15.0), "B": (-356.0, 15.0), "C": (-356.0, 9.0), "D": (-368.0, 9.0)}
    g.begin_trickle(["A", "B"], 1956.0)
    assert "B" not in g.home_pad


# ----- T9-140: the column check uses the plan's pad spacing (timing feedback) -----------------------
def test_t9_140_drones_over_pads_24m_apart_never_hold_each_other():
    """b015: a lander hovering over its pad and a take-off climbing over a pad 24 m away waited
    for each other (the old limit 21 + 4 = 25 m > 24 m). Straight over pads 24 m apart they are
    >= 24 m apart at any heights; with column_limit_extra_m 3.5 the limit is the REAL R_SAFE 20
    + 3.5 = 23.5 m, so the climb goes. A drone really closer still blocks."""
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    prof = lambda t: min(70.0, 2.5 * t)                 # climbing from the ground to 70 m
    d = SwapDrone.__new__(SwapDrone)
    d.fcfg = {"airborne_above_m": 1.0}
    d.clock = lambda: 0.0
    d.others = lambda now, v=False: {"lander": (24.0, 0.0, 70.0, 0.0, 0.0, 0.0)}   # 24 m away, 70 m up
    # the old limit (setting None): R_SAFE 21 (20 + 1 m buffer) + 4 m = 25 m -> held
    d.sc = SimpleNamespace(r_safe=21.0, margin_m=4.0, column_predict_s=10.0, runtime_buffer_m=1.0,
                           column_no_closer_eps_m=0.5, column_limit_extra_m=None)
    assert d.column_conflict((0.0, 0.0), prof, 30.0) == "lander"
    d.sc.column_limit_extra_m = 3.5
    assert d.column_conflict((0.0, 0.0), prof, 30.0) is None
    d.others = lambda now, v=False: {"lander": (22.0, 0.0, 70.0, 0.0, 0.0, 0.0)}   # 22 m: blocks
    assert d.column_conflict((0.0, 0.0), prof, 30.0) == "lander"


def test_t9_140_config_reads_the_column_limit_and_column_ops_is_off():
    cfg = load_config()
    assert float(cfg["swaps"]["column_limit_extra_m"]) == 3.5
    assert cfg["swaps"]["timing"]["column_ops"] is False


# ----- T9-146: a yielder held in its DESCENT steps back up its own column (e006 seed 1) ----------
def _descent_yield_stub(third=None):
    s = _yield_stub(third=third)
    s.mcfg = dict(s.mcfg, yield_climb_descent=True)
    s._descent_yield_z0 = None
    return s


def test_t9_146_a_yielding_lander_steps_back_up_but_never_above_its_start():
    from mission.agents.flight import MissionDrone
    s = _descent_yield_stub()
    z = s.drone.telemetry().z
    up = MissionDrone.descent_yield_rate(s, 200.0, z + 19.0)
    assert up is not None and 0.0 < up <= s.mcfg["yield_climb_mps"]
    assert s._descent_yield_z0 == z                                     # the step-up is measured from here
    assert MissionDrone.descent_yield_rate(s, 200.0, z + 0.2) is None   # the descent began here: no room
    s._descent_yield_z0 = z - s.mcfg["yield_climb_m"]                   # already yield_climb_m up
    assert MissionDrone.descent_yield_rate(s, 200.0, z + 19.0) is None


def test_t9_146_no_step_up_when_off_too_early_or_without_a_yield():
    from mission.agents.flight import MissionDrone
    s = _descent_yield_stub()
    z = s.drone.telemetry().z
    assert MissionDrone.descent_yield_rate(s, 156.0, z + 19.0) is None  # yielded only 1 s ago
    s.mcfg = dict(s.mcfg, yield_climb_descent=False)
    assert MissionDrone.descent_yield_rate(s, 200.0, z + 19.0) is None  # switched off (T7r2)
    s.mcfg = dict(s.mcfg, yield_climb_descent=True)
    s.end_formation = True
    assert MissionDrone.descent_yield_rate(s, 200.0, z + 19.0) is None  # D63 d: T7r2's end landing
    s.end_formation = False
    s._mutual_yield = None
    assert MissionDrone.descent_yield_rate(s, 200.0, z + 19.0) is None


def test_t9_146_the_step_up_stops_below_a_drone_waiting_above():
    """e006 s1: drone 9 waited 19 m beside the lander's column, 19 m above it: the lander may
    step up only until that drone is R_SAFE + hold_margin_m away (not at all if it is too near)."""
    import math
    from mission.agents.flight import MissionDrone
    s = _descent_yield_stub()
    t = s.drone.telemetry()
    lim = s.params["R_SAFE"] + s.mcfg["hold_margin_m"]
    s = _descent_yield_stub(third=(t.x + 19.0, t.y, t.z + 19.0))
    up = MissionDrone.descent_yield_rate(s, 200.0, t.z + 19.0)
    room = 19.0 - math.sqrt(lim * lim - 19.0 * 19.0)                    # how far up we may go
    assert room > 0.3 and up is not None and 0.0 < up <= min(room, s.mcfg["yield_climb_mps"])
    s = _descent_yield_stub(third=(t.x + 19.0, t.y, t.z + math.sqrt(lim * lim - 19.0 * 19.0) + 0.1))
    assert MissionDrone.descent_yield_rate(s, 200.0, t.z + 19.0) is None


def test_t9_146_in_a_tie_the_lander_yields_to_a_drone_that_is_not_landing():
    from types import SimpleNamespace
    from mission.agents import swap as swap_mod

    cls = next(c for c in vars(swap_mod).values()
               if isinstance(c, type) and "yield_priority" in vars(c))

    def me(state, on=True):
        return SimpleNamespace(state=state, end_formation=False, mcfg=dict(yield_climb_descent=on),
                               sc=SimpleNamespace(back_alt=74.0, out_alt=47.0),
                               drone=SimpleNamespace(telemetry=lambda: SimpleNamespace(z=55.0)))

    out = SimpleNamespace(state="job_out", z=47.0)
    lander = SimpleNamespace(state="landing", z=55.0)
    assert cls.yield_priority(me("landing"), "x", out) is True
    assert cls.yield_priority(me("job_out"), "x", lander) is False
    assert cls.yield_priority(me("landing"), "x", lander) is None      # two landers: the names decide
    assert cls.yield_priority(me("landing", on=False), "x", out) is None


def test_dry_batch_compresses_big_tables_and_health_still_reads_them(tmp_path):
    """T9-150 (29 Nov: 469 run folders of ~1 GB filled the disk and killed b018 and r005): a
    finished dry run's two big tables are gzipped after its checks - lossless - and the health
    check gives the same ages from the compressed file."""
    import gzip
    import importlib.util
    from analysis.dry_health import table_ages
    spec = importlib.util.spec_from_file_location("dry_batch", "tools/t9loop/dry_batch.py")
    db = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(db)
    run = tmp_path / "run"
    run.mkdir()
    rows = "t_common_s,observer,subject,age_s\n" + "".join(f"{t},a,b,{0.2 + 0.01 * t}\n1,GCS,a,9\n" for t in range(50))
    (run / "tables.csv").write_text(rows)
    (run / "links.csv").write_text("t_common_s,a,b,up\n1,a,b,1\n")
    (run / "telemetry.csv").write_text("t_common_s,drone\n1,a\n")
    before = table_ages(str(run))
    assert len(before) == 50
    db.compress_run(str(run))
    assert not (run / "tables.csv").exists() and not (run / "links.csv").exists()
    assert (run / "telemetry.csv").exists()                              # only the two big tables
    assert gzip.open(run / "tables.csv.gz", "rt").read() == rows         # lossless
    assert table_ages(str(run)) == before
    db.compress_run(str(run))                                            # twice: nothing to do, no error
    assert db.disk_free_gb() > 0


# ----- T9-156: a yielder held in its CLIMB steps back down its own column (b019 s5/s8/s9) -----------
def _climb_yield_stub(third=None):
    s = _yield_stub(third=third)
    s.mcfg = dict(s.mcfg, yield_step_down_climb=True)
    s._climb_yield_z0 = None
    return s


def test_t9_156_a_yielding_climber_steps_back_down_but_never_below_its_start():
    from mission.agents.flight import MissionDrone
    s = _climb_yield_stub()
    z = s.drone.telemetry().z
    down = MissionDrone.climb_yield_rate(s, 200.0, z - 19.0)
    assert down is not None and -s.mcfg["yield_climb_mps"] <= down < 0.0
    assert s._climb_yield_z0 == z                                       # the step-down is measured from here
    assert MissionDrone.climb_yield_rate(s, 200.0, z - 0.2) is None     # the climb began here: no room
    s._climb_yield_z0 = z + s.mcfg["yield_climb_m"]                     # already yield_climb_m down
    assert MissionDrone.climb_yield_rate(s, 200.0, z - 19.0) is None


def test_t9_156_no_step_down_when_off_too_early_or_without_a_yield():
    from mission.agents.flight import MissionDrone
    s = _climb_yield_stub()
    z = s.drone.telemetry().z
    assert MissionDrone.climb_yield_rate(s, 156.0, z - 19.0) is None    # yielded only 1 s ago
    s.mcfg = dict(s.mcfg, yield_step_down_climb=False)
    assert MissionDrone.climb_yield_rate(s, 200.0, z - 19.0) is None    # switched off
    s.mcfg = dict(s.mcfg, yield_step_down_climb=True)
    s.end_formation = True
    assert MissionDrone.climb_yield_rate(s, 200.0, z - 19.0) is None    # D63 d: T7r2's end landing
    s.end_formation = False
    s._mutual_yield = None
    assert MissionDrone.climb_yield_rate(s, 200.0, z - 19.0) is None


def test_t9_156_the_step_down_stops_above_a_drone_below():
    """A third drone 10 m beside our column and 15 m below us: we may step down only until it is
    R_SAFE + hold_margin_m away - here not at all (it is already nearer than that)."""
    from mission.agents.flight import MissionDrone
    s0 = _climb_yield_stub()
    t = s0.drone.telemetry()
    s = _climb_yield_stub(third=(t.x + 10.0, t.y, t.z - 15.0))
    assert MissionDrone.climb_yield_rate(s, 200.0, t.z - 19.0) is None
    s = _climb_yield_stub(third=(t.x + 10.0, t.y, t.z + 15.0))         # above us: stepping down opens it
    assert MissionDrone.climb_yield_rate(s, 200.0, t.z - 19.0) is not None


def test_t9_156_157_switches_default_on():
    from mission.settings import load_params
    from mission.swaps import SwapCfg
    cfg = _cfg("inflight")
    sc = SwapCfg(cfg, load_params(cfg["params_file"]))
    assert sc.yield_step_down_climb and sc.end_relay_wait_high and sc.end_relay_wait_gap_m == 4.0


# ----- T9-157: the relay that leaves at the end waits ABOVE the chain (b019 s2/s4/s11) --------------
def _end_wait_relay(on_roster):
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    d = SwapDrone.__new__(SwapDrone)
    d.sc = SimpleNamespace(end_d63=True, end_relay_wait_high=True, end_relay_wait_gap_m=4.0, back_alt=74.0, climb=5.0)
    d.params = {"R_SAFE": 21.0}                        # (run-time value: 20 + 1 m buffer)
    d.name, d.role, d.index, d.stop_after = "r13", "relay", 3, 1907.0
    d.relay_names = {0: "r5", 1: "r21", 2: "r11"}
    if on_roster:
        d.relay_names[3] = "r13"
    d.log = SimpleNamespace(event=lambda *a, **k: None)
    return d


def test_t9_157_relay_off_the_roster_at_the_end_climbs_above_the_chain_and_waits():
    d = _end_wait_relay(on_roster=False)
    z, vz = d._end_wait_height(1906.5, 20.0)
    assert z == 20.0 and vz == 5.0                     # the first tick: starts from the chain's height
    z, vz = d._end_wait_height(1908.5, 20.0)
    assert z == 30.0 and vz == 5.0                     # 5 m/s (swaps.climb_mps)
    z, vz = d._end_wait_height(1930.0, 20.0)
    assert z == 49.0 and vz == 0.0                     # 74 - (R_SAFE 20 + buffer 1) - 4: waits there
    assert z - 20.0 >= d.params["R_SAFE"] and d.sc.back_alt - z >= d.params["R_SAFE"]
    # T9-147 "stays": back on the roster -> comes down again to its place
    d.relay_names[3] = "r13"
    z, vz = d._end_wait_height(1932.0, 20.0)
    assert z == 39.0 and vz == -5.0
    z, vz = d._end_wait_height(1940.0, 20.0)
    assert z == 20.0 and vz == 0.0 and d._end_wait_z is None


def test_t9_157_no_climb_on_the_roster_before_the_end_or_switched_off():
    d = _end_wait_relay(on_roster=True)
    assert d._end_wait_height(1906.5, 20.0) == (20.0, 0.0)       # still a relay of the chain
    d = _end_wait_relay(on_roster=False)
    d.stop_after = None                                           # the mission has not ended
    assert d._end_wait_height(1000.0, 20.0) == (20.0, 0.0)
    d = _end_wait_relay(on_roster=False)
    d.sc.end_relay_wait_high = False                              # switched off (old: waits in the chain)
    assert d._end_wait_height(1906.5, 20.0) == (20.0, 0.0)
    d = _end_wait_relay(on_roster=False)
    d.sc.back_alt = 50.0                                          # layers too close: no safe height, stays
    d._end_wait_height(1906.5, 20.0)
    assert d._end_wait_height(1930.0, 20.0) == (20.0, 0.0)


def test_t9_182_a_yielding_lander_may_step_back_up_to_its_approach_height():
    """b028 s4, s9: a lander that yielded to a spare leaving at 47 m stopped 12 m up (56.8 m),
    still 10 m above the spare's way out, and neither moved for 935 s. yield_descent_climb_m lets a
    DESCENT's yield climb further (never above where the descent began); unset, yield_climb_m."""
    from mission.agents.flight import MissionDrone
    s = _descent_yield_stub()
    z = s.drone.telemetry().z
    s._descent_yield_z0 = z - s.mcfg["yield_climb_m"]                   # already yield_climb_m up
    assert MissionDrone.descent_yield_rate(s, 200.0, z + 19.0) is None  # (unset: the old 12 m)
    s.mcfg = dict(s.mcfg, yield_descent_climb_m=30.0)
    assert MissionDrone.descent_yield_rate(s, 200.0, z + 19.0) is not None
    s._descent_yield_z0 = z - 30.0
    assert MissionDrone.descent_yield_rate(s, 200.0, z + 19.0) is None  # 30 m up: no further
    assert float(load_config()["swaps"]["yield_descent_climb_m"]) >= 27.0   # (back over the 47 m layer)


def test_t9_188_a_slow_drift_does_not_drag_the_hold_point_forward():
    """b030 s2: held 4 m behind drone 7, drone 18 drifted forward at 0.05 m/s; the hold point followed
    every drift and 20 hold/end cycles took it to 0.3 m. The point now moves only while we still
    brake faster than hold_point_move_min_mps (Review 2's 18 m overshoot from 9 m/s still moves it)."""
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    from mission.settings import load_config
    sc = SimpleNamespace(hold_point_move_min_mps=0.5)
    drift = SimpleNamespace(drone=SimpleNamespace(telemetry=lambda: SimpleNamespace(x=-240.0, y=100.2, vx=0.0, vy=0.05)), sc=sc)
    assert SwapDrone.hold_point(drift, -240.0, 100.0, (0.0, 1.0)) == (-240.0, 100.0)
    brake = SimpleNamespace(drone=SimpleNamespace(telemetry=lambda: SimpleNamespace(x=-240.0, y=110.0, vx=0.0, vy=4.0)), sc=sc)
    assert SwapDrone.hold_point(brake, -240.0, 100.0, (0.0, 1.0)) == (-240.0, 110.0)
    assert float(load_config()["swaps"]["hold_point_move_min_mps"]) == 0.5


def test_t9_189_the_slide_goes_once_the_old_relay_is_heard_on_the_ground():
    """b030 s10: the old relay of place 0 went home in the end's first wave and landed (heard at
    0.2 m); "heard and low" kept spare 5 beside the place for 2,494 s. On the ground it is gone. A
    heard relay still at 20 m keeps the spare waiting, as T9-90 wants."""
    from types import SimpleNamespace
    from mission.settings import load_config
    d = _slide_drone()
    d.sc.slide_old_landed = True
    d.fcfg = {"airborne_above_m": 1.0}
    assert d.slide_may_start(SimpleNamespace(z=0.2, recv_t=99.5), "old", 100.0, 70.0, 21.4) is True
    assert d.slide_may_start(SimpleNamespace(z=20.0, recv_t=99.5), "old", 100.0, 70.0, 21.4) is False
    assert load_config()["swaps"]["slide_old_landed"] is True


def test_t9_190_no_degrade_while_the_holder_is_still_on_its_pad():
    """b030 s5: an early handover (T9-51) made spare d10, still on its pad, lane 7's holder; its real
    take-off was its FIRST sortie's, so the next job (26) found its battery spent and degraded the
    lane in the same second. A holder still on the ground has no battery deadline yet; once it has
    taken off again (track_takeoffs), its new take-off counts."""
    from types import SimpleNamespace
    from mission.agents.swap_gcs import SwapGcs
    from mission.settings import load_config
    g = SwapGcs.__new__(SwapGcs)
    g.sc = SimpleNamespace(degrade_in_turn=True, cap_s=1080.0, degrade_margin_s=10.0, degrade_holder_on_ground=True)
    g.shift = 0.0
    g.lanes, g.relays = {7: "d10"}, {}
    g.real_takeoff = {"d10": 20.0}                            # (its first sortie)
    states = {"d10": "ready"}
    g.st = states.get
    j26 = dict(num=26, kind="surveyor", pos=7, status="planned", handover_t=1800.0, land_t=1970.0,
               tired_takeoff_t=1250.0)
    g.jobs = [j26]
    assert g.hard_leave_t(j26) == math.inf                    # on its pad: no deadline (was 20 + 1080 - 170 - 10)
    states["d10"] = "taking_off"
    g.real_takeoff["d10"] = 1230.0
    assert g.hard_leave_t(j26) == pytest.approx(1230.0 + 1080.0 - 170.0 - 10.0, abs=0.1)
    assert load_config()["swaps"]["degrade_holder_on_ground"] is True


def test_t9_192_a_climb_ending_near_the_height_limit_slows_down_before_its_top():
    """b032, 9 of 10 runs: a relieved relay climbing to the 74 m home layer at the catch-up pace
    (7 m/s) went to 80.1-81.4 m, over the 80 m limit, because the climb's target stopped dead at
    74 m. Now the target slows down over the last metres; a climb that ends well under the limit
    (the 47 m way out) keeps its speed, and so does everything with the switch off."""
    from mission.settings import load_config
    from mission.swaps import climb_top_speed
    s = load_config()["swaps"]
    g, a = float(s["climb_top_guard_m"]), float(s["climb_top_accel_mps2"])
    assert climb_top_speed(7.0, 40.0, 74.0, 80.0, g, a) == 7.0           # far below the top: full speed
    assert climb_top_speed(7.0, 73.0, 74.0, 80.0, g, a) < 2.0            # 1 m under the top: slow
    assert climb_top_speed(7.0, 74.0, 74.0, 80.0, g, a) <= 0.3           # at the top: (nearly) stopped
    assert climb_top_speed(7.0, 46.0, 47.0, 80.0, g, a) == 7.0           # the way out's climb: unchanged
    assert climb_top_speed(7.0, 73.0, 74.0, 80.0, None, a) == 7.0        # switched off
    # flown as steps of 0.1 s, with the command following at no more than 2.5 m/s^2 (the governor's
    # limit): the command never passes the top by more than a few cm (it passed it by 4.5 m before)
    z, v, top, dt, peak = 20.0, 0.0, 74.0, 0.1, 0.0
    for _ in range(600):
        want = climb_top_speed(7.0, z, top, 80.0, g, a) if z < top else 0.0
        v += max(-2.5 * dt, min(2.5 * dt, want - v))
        z += v * dt
        peak = max(peak, z)
    assert top - 0.5 <= peak <= top + 0.2


def _t9_194_gcs():
    from types import SimpleNamespace
    from mission.agents.swap_gcs import SwapGcs
    g = SwapGcs.__new__(SwapGcs)
    g.sc = SimpleNamespace(pads_heard_occupied=True, end_form_pads_kept=True)
    g.name = "GCS"
    g.plan = SimpleNamespace(spawn_pads={"d7": (-362.0, -9.0), "d10": (-356.0, 9.0), "d2": (-368.0, 3.0),
                                         "d1": (-374.0, 15.0), "e1": (-356.0, -3.0), "e2": (-356.0, 3.0)})
    g.lost = set()
    g.drones = ["d7", "d10", "d2", "d1"]
    g.table = SimpleNamespace(get=lambda n: None)
    events = []
    g.log = SimpleNamespace(event=lambda t, kind, **kw: events.append((kind, kw)))
    return g, events


def test_t9_194_a_late_handover_does_not_get_a_pad_reserved_for_the_formation():
    """b032 s7: handover 26 (1,976 s, after the mission end, the two wave pads used up) gave tired
    drone 10 its planned pad (-362, -9) - the pad reserved at the end for lane 3's holder, drone 7,
    which then landed on top of drone 10 (1.8 m). The reserved pads now count as taken."""
    from mission.settings import load_config
    g, _ev = _t9_194_gcs()
    g.pad_now = {"d7": (-362.0, -9.0), "d10": (-356.0, 9.0), "d2": (-368.0, 3.0), "d1": (-374.0, 15.0)}
    states = {"d7": "sweeping", "d10": "sweeping", "d2": "in_place", "d1": "ready"}
    g.st = states.get
    g.jobs = []
    g._end = {"wave_pads": [], "form_pads": {("surveyor", 3): (-362.0, -9.0)}}
    j = {"land_pad": (-362.0, -9.0)}
    pad = g._landing_pad(j, "d10")
    assert pad != (-362.0, -9.0) and pad != (-374.0, 15.0)        # not the reserved pad, not d1's
    g.sc.end_form_pads_kept = False
    assert g._landing_pad(j, "d10") == (-362.0, -9.0)             # (the old behaviour, switch off)
    assert load_config()["swaps"]["end_form_pads_kept"] is True


def test_t9_194_every_trickle_pad_is_checked_before_the_trickle_starts():
    """b029 s11 / b032 s7: the trickle sent holders to pads nothing had checked. A pad with a drone
    parked on it, flying home to it, heard on it, or given twice is replaced by a free one."""
    from types import SimpleNamespace
    from mission.agents.swap_gcs import SwapGcs
    g, events = _t9_194_gcs()
    # d10 (not in the trickle) is flying home to d7's pad; d1 is heard sitting on d2's pad
    g.pad_now = {"d7": (-362.0, -9.0), "d10": (-362.0, -9.0), "d2": (-368.0, 3.0), "d1": (-374.0, 15.0)}
    g.home_pad = {"d7": (-362.0, -9.0), "d2": (-368.0, 3.0)}
    states = {"d7": "waiting_home", "d2": "waiting_home", "d10": "pad_approach", "d1": "ready"}
    g.st = states.get
    heard = {"d1": SimpleNamespace(x=-368.0, y=3.0, z=0.2)}
    g.table = SimpleNamespace(get=heard.get)
    g._trickle = ["d7", "d2"]
    SwapGcs._end_check_trickle_pads(g, 2134.0)
    bad = {(-362.0, -9.0), (-368.0, 3.0), (-374.0, 15.0)}          # d10's, heard occupied, d1's own
    assert g.home_pad["d7"] not in bad and g.home_pad["d2"] not in bad
    assert g.home_pad["d7"] != g.home_pad["d2"]
    assert g.pad_now["d7"] == g.home_pad["d7"]
    assert [k for k, _ in events].count("trickle_pad_changed") == 2
    # nothing wrong: nothing changes
    g2, ev2 = _t9_194_gcs()
    g2.pad_now = {"d7": (-362.0, -9.0), "d10": (-356.0, 9.0), "d2": (-368.0, 3.0), "d1": (-374.0, 15.0)}
    g2.home_pad = {"d7": (-362.0, -9.0), "d2": (-368.0, 3.0)}
    g2.st = {"d7": "waiting_home", "d2": "waiting_home", "d10": "landed", "d1": "ready"}.get
    g2._trickle = ["d7", "d2"]
    SwapGcs._end_check_trickle_pads(g2, 2134.0)
    assert g2.home_pad == {"d7": (-362.0, -9.0), "d2": (-368.0, 3.0)} and not ev2
