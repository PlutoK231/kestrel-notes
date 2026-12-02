"""T10 part A (D70): the conductor (mission/conductor/).

What these tests prove (TASKS.md T10, Order 2 and part A item 2):
  - the COMMIT RULE: nothing that was streamed is ever changed;
  - the ONE check gives the same verdict as SwapPlanner.verify() on the same tracks;
  - each grant refuses a conflicting case and changes nothing when it does;
  - the westmost hold fixes can always descend (no deadlock by construction);
  - tracks are flyable (jumps are found and repaired), the TRACK carries the ARM / LAND flags,
    a late drone gets a re-timed future, relay positions come from one switchable place.
"""
import json
import math

import numpy as np
import pytest

from mission.conductor import checks
from mission.conductor.geometry import Geometry
from mission.tools.t10_conductor_fast import make, run

D56 = "runs/swap_plans/design/d56.json"


def fresh():
    return make()


@pytest.fixture(scope="module")
def flown():
    """One conductor ticked for 300 s from the formation in place (lifts and handovers happen),
    with every TRACK it returned kept."""
    c = fresh()
    sent = []
    orig = c.stream

    def keep(t):
        out = orig(t)
        sent.append((t, {n: (m["t_start"], m["points"].copy()) for n, m in out.items()}))
        return out
    c.stream = keep
    run(c, seed=4, start_at=330.0, stop_at=630.0)
    return c, sent


# ---------------------------------------------------------------------- the commit rule (R2)
def test_streamed_points_never_change(flown):
    c, sent = flown
    assert c.metrics["grants_lift"] >= 3 and c.metrics["grants_handover"] >= 2      # things did change
    assert c.metrics["commit_violations"] == 0
    for t, msgs in sent:
        for n, (t_start, pts) in msgs.items():
            i0 = c.i(t_start)
            now = c.R[n][i0:i0 + len(pts)]
            assert np.allclose(pts[:len(now)], now), f"{n} was sent other points at {t} than its track has now"


def test_commit_before_the_stream_is_cut_off():
    c = fresh()
    c.tick(400.0, {})
    n = c.names[0]
    before = c.R[n].copy()
    cand = before + 5.0
    c.commit(n, cand, c.sent[n] - 3)                       # tries to change 3 streamed steps
    assert c.metrics["commit_violations"] == 1
    assert np.array_equal(c.R[n][:c.sent[n] + 1], before[:c.sent[n] + 1])       # the streamed part is untouched
    assert np.array_equal(c.R[n][c.sent[n] + 1:], cand[c.sent[n] + 1:])


def test_track_message_shape_and_flags(flown):
    c, sent = flown
    t, msgs = sent[-1]
    for n, (t_start, pts) in msgs.items():
        assert pts.shape == (13, 3) and t_start == pytest.approx(t)            # 6 s at 0.5 s (design 5)
    c2 = fresh()
    out = c2.tick(400.0, {})
    assert set(out) == {n for n in c2.names if c2.state[n] != "ground"}          # drones resting on the ground get nothing
    assert all(m["land_k"] is None and m["dt"] == 0.5 and m["arm"] == (c2.state[n] == "prep") for n, m in out.items())
    # a preparing spare gets the ARM flag; a descending one the LAND index
    sp_name = next(n for n in c2.names if c2.state[n] == "ground")
    c2.state[sp_name] = "prep"
    w = c2.names[0] if c2.state[c2.names[0]] == "work" else next(n for n in c2.names if c2.state[n] == "work")
    c2.state[w] = "descend"
    c2.land_t[w] = 403.0
    out = c2.stream(401.0)
    assert out[sp_name]["arm"] is True
    assert out[w]["land_k"] == 4                            # 403.0 is 4 steps of 0.5 s after 401.0


# ---------------------------------------------------------------------- the one check = verify()
def test_check_gives_verify_s_verdict_on_the_same_tracks():
    """SwapPlanner.verify() rebuilds a whole saved schedule (d56) and checks it. The conductor's
    check_all() on exactly those tracks must report the same separation (distance, verdict) and
    the same radio verdict."""
    from mission.settings import load_config, load_params
    from mission.swap_plan import saved_planner
    from mission.swaps import apply_inflight_layers
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    apply_inflight_layers(cfg)
    params = load_params(cfg["params_file"])
    sp, jobs = saved_planner(json.load(open(D56)), cfg, params, kit_manifest(24))
    ver = sp.verify(jobs)
    g = sp.grid
    i0 = g.i(sp.t0)
    cols = [sp.workers(i0, g.n, sp.last_windows, sp.last_skips)]
    cols += [sp._track_slice(tr, i0, g.n)[:, None, :] for tr in sp.last_tracks]
    A = np.concatenate(cols, axis=1)
    hop = cfg["planner"]["hop_margin"] * sp.sc.r_comm
    for sep in (sp.sc.r_safe, sp.sc.r_safe + sp.sc.margin_m - 1e-6):
        mine = checks.check_all(A, sp.air, sep, sp.plan.gcs_xyz, hop)
        assert mine["separation"]["min_m"] == pytest.approx(ver["separation"]["min_m"], abs=0.01)
        assert mine["radio"]["pass"] == ver["radio"]["pass"]
    assert checks.check_all(A, sp.air, sp.sc.r_safe, sp.plan.gcs_xyz, hop)["separation"]["pass"] == ver["separation"]["pass"]
    assert checks.check_all(A, sp.air, sp.sc.r_safe + sp.sc.margin_m - 1e-6, sp.plan.gcs_xyz, hop)["separation"]["pass"] \
        == ver["separation"]["planned_margin_ok"]


def test_grant_check_and_whole_plan_check_agree(flown):
    """The per-grant check (one drone against the committed rest) and the whole-plan check see
    the same closest pair."""
    c, _ = flown
    a, b = c.i(630.0), c.i(690.0)
    A = c.chk.B[:, a:b].transpose(1, 0, 2)
    whole = checks.check_all(A, c.chk.air_z, c.chk.sep_m, c.geo.gcs, c.chk.hop_m)["separation"]["min_m"]
    each = []
    for n in c.names:
        k = c.chk.idx[n]
        others = [j for j in range(len(c.names)) if j != k]
        each.append(checks.one_min(c.chk.B[k, a:b], c.chk.Bair[k, a:b], c.chk.B[others, a:b], c.chk.Bair[others, a:b])[0])
    assert min(each) == pytest.approx(whole)


# ---------------------------------------------------------------------- every grant refuses a conflict
def _park(c, name, xyz):
    """Put drone `name` at a standing point for ever (a committed track), as a test obstacle."""
    c.R[name][:] = xyz
    c.state[name] = "home"
    c.chk.load(c.R)


def test_lift_refused_when_the_climb_is_blocked():
    c = fresh()
    t = 420.0
    c.tick(t, {})
    j = c.next_planned()
    spare = next(n for n in c.names if c.state[n] == "ground")
    other = next(n for n in c.names if c.state[n] == "ground" and n != spare)
    _park(c, other, (c.pad[spare][0], c.pad[spare][1], 30.0))      # hovering in the spare's climb column
    c.state[spare] = "prep"
    c.ready[spare] = True
    j.update(spare=spare, state="prep", prep_t=t, lift_planned=t, cursor=0)
    before = c.R[spare].copy()
    res = None
    for _ in range(40):                                    # (the options are tried a few per tick)
        c._lift_budget = int(c.c["options_per_tick"])      # (each tick starts with a fresh budget, Review 1)
        res = c.try_lift(j, t, c.ts[c.i(t + c.snip)], c.i(t + c.snip))
        if res is not None:
            break
    assert res is False and j["state"] == "prep"
    assert np.array_equal(c.R[spare], before)              # a refused grant changes nothing (R5)
    assert any(k.startswith("lift:sep") for k in c.chk.refusals)


def test_handover_refused_without_a_free_fix_and_descent_on_a_pad_clash():
    c = fresh()
    run(c, seed=1, start_at=330.0, stop_at=400.0)          # the first relay spare is out
    j = next(j for j in c.jobs if j["state"] == "out")
    grounded = [n for n in c.names if c.state[n] == "ground"]
    for k in range(len(c.geo.fixes)):                      # every hold fix taken
        c.fix_of[f"x{k}"] = k
    n_before = c.metrics["grants_handover"]
    i_new = c.i(400.0 + c.snip)
    assert c.try_handover(j, 400.0, i_new, max(j["H"], c.ts[i_new])) is False
    assert c.metrics["grants_handover"] == n_before and j["state"] == "out"
    assert c.chk.refusals.get("handover:nofix", 0) >= 1
    # DESCENT: a drone at a fix, every pad's low window booked by someone else -> refused
    c.fix_of.clear()
    d = grounded[0]
    q = c.geo.fix_xy(0)
    _park(c, d, (q[0], q[1], c.sc.back_alt))
    c.fix_of[d] = 0
    c.takeoff[d] = 100.0
    c.ops += [(p, 0.0, 1e9, "someone") for p in c.geo.all_pads]
    c.grant_descents(400.0, i_new)
    assert c.state[d] == "home" and c.chk.refusals.get("descent:pad", 0) >= 1


def test_westmost_fixes_can_always_descend():
    """Design 4.3: with a drone holding at EVERY hold fix, the two westmost ones can still go
    down (their way to the pads crosses no other fix) - so there is always a drone that can move."""
    c = fresh()
    c.tick(420.0, {})
    ground = [n for n in c.names if c.state[n] == "ground"]
    assert len(ground) >= len(c.geo.fixes)
    for k, q in enumerate(c.geo.fixes):
        _park(c, ground[k], (q[0], q[1], c.sc.back_alt))
        c.fix_of[ground[k]] = k
        c.takeoff[ground[k]] = 100.0 + k
    west = sorted(range(len(c.geo.fixes)), key=lambda k: c.geo.fixes[k][0])[:2]
    c.grant_descents(421.0, c.i(421.0 + c.snip))
    down = [n for n in ground if c.state[n] == "descend"]
    assert any(c.geo.fixes.index(tuple(c.R[n][c.i(421.0)][:2])) in west for n in down)
    assert c.metrics["grants_descent"] >= 1


# ---------------------------------------------------------------------- flyable tracks (design L9)
def test_jump_found_and_repaired():
    n = 200
    A = np.zeros((n, 3))
    A[:, 2] = 47.0
    A[:, 0] = np.arange(n) * 0.5 * 9.0                      # 9 m/s east
    A[100:, 0] += 30.0                                     # a 30 m jump (60 m/s for one step)
    bad = checks.first_unflyable(A, 0.5, 10.0, 5.5, 0.5)
    assert bad is not None and bad[0] == 99 and bad[2] == "h"
    assert checks.smooth_jumps(A, 50, n, 0.5, 10.0, 9.5, 0.5) == 1
    assert checks.first_unflyable(A, 0.5, 10.0, 5.5, 0.5) is None
    assert np.array_equal(A[:50, 0], np.arange(50) * 0.5 * 9.0)      # nothing before the commit point moved
    B = np.zeros((20, 3))
    B[:, 2] = np.arange(20) * 0.5 * 8.0                     # 8 m/s climb: too fast
    assert checks.first_unflyable(B, 0.5, 10.0, 5.5, 0.5)[2] == "v"


def test_committed_tracks_are_flyable(flown):
    c, _ = flown
    a, b = c.i(330.0), c.i(630.0 + c.snip)
    for n in c.names:
        assert checks.first_unflyable(c.R[n][a:b], c.g.dt, 10.0, 5.5, c.chk.air_z) is None, n


# ---------------------------------------------------------------------- lateness (design 6)
def test_late_drone_gets_a_retimed_future():
    c = fresh()
    t = 420.0
    w = next(n for n in c.names if c.state[n] == "work" and c.pos_of[n][0] == "surveyor")
    for k in range(5):                                     # 3 s behind on its lane for 4 s
        hb = {w: {"t": t, "pos": tuple(c.R[w][c.i(t - 3.0)])}}
        c.tick(t, hb)
        t += 1.0
    assert c.metrics.get("late_drones", 0) >= 1
    assert c.metrics.get("late_retimed", 0) + c.metrics.get("late_refused", 0) >= 1
    assert c.metrics["commit_violations"] == 0


def test_silent_drone_becomes_a_keep_out_tube():
    c = fresh()
    w = next(n for n in c.names if c.state[n] == "work")
    c.tick(420.0, {w: {"t": 420.0, "pos": tuple(c.R[w][c.i(420.0)])}})
    c.tick(425.0, {})                                      # 5 s without a heartbeat
    assert w in c.silent and c.chk.tube[c.chk.idx[w]] == pytest.approx(15.0)       # 3 m/s x 5 s
    c.tick(426.0, {w: {"t": 426.0, "pos": tuple(c.R[w][c.i(426.0)])}})
    assert w not in c.silent and c.chk.tube[c.chk.idx[w]] == 0.0


# ---------------------------------------------------------------------- relay positions: one place (item 5a)
def test_relay_layout_switch():
    c = fresh()
    geo = c.geo
    key = geo.relay_keys[1]
    j = geo.relay_keys.index(key)
    t = 600.0
    assert np.allclose(geo.relay_place(key, t)[:2], c.sp.rel[len(geo.relay_keys)][geo.i(t), j])     # D50's chain
    # columns (D71; Review 1 item 3): the same switch, through build_planner (Dev 2's columns.py
    # writes them into the planner, the 4th relay becomes a spare)
    import copy
    from mission.conductor.geometry import build_planner
    from mission.settings import load_config, load_params
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = copy.deepcopy(load_config())
    cfg["conductor"]["relays"] = "columns"
    man = kit_manifest(24)
    sp2, spares2, cfg2 = build_planner(cfg, load_params(cfg["params_file"]), man)
    g2 = Geometry(sp2, cfg2, man)
    cc = cfg2["conductor"]
    assert len(g2.relay_keys) == len(cc["columns_x"]) == 3 and len(spares2) == 12
    for k, key in enumerate(g2.relay_keys):
        p = g2.relay_place(key, t)
        assert p[0] == pytest.approx(cc["columns_x"][k]) and p[1] == pytest.approx(cc["columns_y_frac"][k] * sp2.ly[g2.i(t)])
        b = g2.relay_beside(key, (1, 0.0), t)
        assert math.dist(b[:2], p[:2]) == pytest.approx(sp2.sc.relay_side_m)


def test_v_fence_at_100_m_in_this_mode():
    c = fresh()
    assert c.cfg["geofence"]["v"]["edge_half_width_m"] == 100
    X, Y = np.array([-250.0, -250.0, -365.0, -365.0]), np.array([98.0, 101.0, 19.0, 22.0])
    assert c.geo.inside_v(X, Y, 1.0).tolist() == [True, False, True, False]


# ---------------------------------------------------------------------- the GCS hook (mission.mode conductor)
def test_gcs_hook_runs_the_conductor_from_what_the_gcs_heard():
    """ConductorHook (mission/agents/swap_gcs.py): built at the real START, ticks once per sim
    second from the neighbour table and sends one TRACK per airborne / preparing drone."""
    from mission.agents.base import NeighbourTable
    from mission.agents.swap_gcs import ConductorHook
    from mission.settings import load_config, load_params
    from mission.tools.t6a_dry_run import kit_manifest

    class Log:
        def __init__(self):
            self.events = []

        def event(self, t, kind, **kw):
            self.events.append((t, kind, kw))

    class Gcs:
        name = "gcs"

        def __init__(self):
            self.table, self.log, self.tracks = NeighbourTable(2.0), Log(), []

        def send_track(self, n, msg, now):
            self.tracks.append((now, n, msg))

    cfg = load_config()
    params = load_params(cfg["params_file"])
    gcs = Gcs()
    hook = ConductorHook(gcs, cfg, params, kit_manifest(24))
    assert hook.cycle(100.0) is False                       # before START: nothing
    hook.begin(450.3, t0=449.0, takeoff={})                # START came 60 s later than the model's 389
    c = hook.conductor
    assert c.t_start == pytest.approx(449.0) and c.t_end == pytest.approx(1906.08 + 60.0, abs=0.01)
    seq = 0
    for now in (451.0, 451.5, 452.0, 453.0):               # the GCS loop runs faster than the tick
        for n in c.names:                                  # every drone heard, on its track
            seq += 1
            x, y, z = c.R[n][c.i(now)]
            gcs.table.update(n, {"pos": (x, y, z), "vel": (0, 0, 0), "clock": now, "role": "", "slot": 0,
                                 "state": "", "seq": seq, "extra": {}}, now)
        hook.cycle(now)
    ticks = sorted({m["t_start"] for _now, _n, m in gcs.tracks})
    assert ticks == [451.0, 452.0, 453.0]                   # one tick per sim second, none twice
    working = [n for n in c.names if c.state[n] == "work"]
    assert {n for now, n, _m in gcs.tracks if now == 453.0} >= set(working)
    assert not c.silent and c.metrics["commit_violations"] == 0
    hook.end(460.0)
    assert c.t_end == 460.0                                 # the mission end starts the conductor's RECALL


# ---------------------------------------------------------------------- T10 Review 1: the spare that left the corridor
def test_pull_inside_moves_only_outside_points_and_ends_inside():
    c = fresh()
    geo = c.geo
    m = 1.5
    P = np.array([[-300.0, 0.0], [-300.0, 95.0], [-300.0, -95.0], [-365.0, 40.0], [-252.0, 130.0], [0.0, 150.0]])
    Qy = geo.pull_inside(P, m, "y")
    assert np.array_equal(Qy[0], P[0]) and np.array_equal(Qy[5], P[5])     # inside already: untouched
    assert np.array_equal(Qy[:, 0], P[:, 0])                               # mode y never moves x
    assert geo.inside_v(Qy[:4, 0], Qy[:4, 1], m - 1e-6).all()
    assert (np.abs(Qy[1:4, 1]) < np.abs(P[1:4, 1])).all()                  # toward the centre line
    Qx = geo.pull_inside(P, m, "x")
    assert np.array_equal(Qx[:4], P[:4]) and np.array_equal(Qx[5], P[5])   # mode x: only beside the mouth
    assert Qx[4, 1] == P[4, 1] and geo.inside_v(Qx[4:5, 0], Qx[4:5, 1], m - 1e-6).all()


def test_inward_retreat_stays_inside_the_v_where_the_wait_beside_leaves_it():
    c = fresh()
    geo, fm = c.geo, c.chk.fence_margin
    spare = next(n for n in c.names if c.state[n] == "ground")
    i1 = c.i(c.t_start + 200.0)
    i2 = c.i(c.t_start + 800.0)
    found = False
    for key in geo.relay_keys:
        for side in geo.side_options(("relay", key)):
            b = geo.beside(("relay", key), side)
            if geo.inside_v(b[i1:i2, 0], b[i1:i2, 1], fm).all() or not geo.inside_v(b[i1:i1 + 1, 0], b[i1:i1 + 1, 1], fm + 1.0).all():
                continue                                  # (this wait never leaves the V, or starts outside)
            found = True
            c.R[spare] = b.copy()
            j = {"pos": ("relay", key), "side": side}
            held = c.retreat_track(spare, j, i1, "y")
            assert geo.inside_v(held[i1:i2, 0], held[i1:i2, 1], fm).all()
            assert held[i2 - 1, 2] == pytest.approx(c.sc.out_alt)          # up at the OUT layer
    assert found                                          # (the chain does have such waits: the reason for R6)


def test_lifts_share_one_budget_per_tick():
    c = fresh()
    calls = []
    own = c.spare_track
    c.spare_track = lambda *a, **k: (calls.append(1), own(*a, **k))[1]
    t = 420.0
    for _ in range(60):
        n0 = len(calls)
        c.tick(t, {n: {"t": t, "pos": tuple(c.R[n][c.i(t)]), "ready": True} for n in c.names})
        assert len(calls) - n0 <= int(c.c["options_per_tick"])
        t += 1.0
    assert calls                                          # (lifts were tried in this minute)


# ---------------------------------------------------------------------- T10 Review 2 item 1b: the emergency override
def _fly_with_one_stopped(c, x, t_stop, stop_s, t_end, hold_m=8.0):
    """Tick the conductor with followers that are exactly on their newest TRACK, except `x`,
    which stands still from t_stop for stop_s and afterwards (Dev 2's no-chase rule) stays where
    it is while it is more than hold_m from its track. Returns (closest airborne pair m, top
    speed m/s, log of positions)."""
    pos = {n: c.R[n][c.i(t_stop - 60.0)].copy() for n in c.names}
    tracks, t = {}, t_stop - 60.0
    dmin, vmax = math.inf, 0.0

    def want(n, t):
        m = tracks.get(n)
        if m is None:
            return pos[n]
        k = (t - m["t_start"]) / m["dt"]
        k0 = int(max(0, min(len(m["points"]) - 2, math.floor(k))))
        w = max(0.0, min(1.0, k - k0))
        return m["points"][k0] * (1 - w) + m["points"][k0 + 1] * w
    while t < t_end:
        hb = {n: {"t": t, "pos": tuple(pos[n])} for n in c.names if c.state[n] not in ("ground", "prep")}
        tracks.update(c.tick(t, hb))
        for step in range(2):                              # two half-second steps per tick
            t += 0.5
            for n in c.names:
                p_new = np.asarray(want(n, t), float)
                if n == x and (t_stop <= t < t_stop + stop_s or
                               (t >= t_stop and np.linalg.norm(p_new - pos[n]) > hold_m)):
                    continue                              # stopped / holding off its track
                if n == x and t >= t_stop:
                    # back within hold_m of its track: it closes the gap at no more than 10 m/s
                    gap = p_new - pos[n]
                    p_new = pos[n] + gap * min(1.0, 5.0 / max(1e-9, float(np.linalg.norm(gap))))
                if pos[n][2] > 0.5 and p_new[2] > 0.5:
                    vmax = max(vmax, float(np.linalg.norm(p_new - pos[n])) / 0.5)
                pos[n] = p_new
            air = [n for n in c.names if pos[n][2] > 0.5]
            for i, a in enumerate(air):
                for b in air[i + 1:]:
                    dmin = min(dmin, float(np.linalg.norm(pos[a] - pos[b])))
    return dmin, vmax


def _two_in_trail(c, t_go, gap_s):
    """Two spares put on the same straight path over the forest (z between the layers, nobody
    else near): `a` leads, `b` follows gap_s behind, both at 9 m/s. Returns (a, b)."""
    a, b = [n for n in c.names if c.state[n] == "ground"][:2]
    for n, lag in ((a, 0.0), (b, gap_s)):
        x = np.clip(-150.0 + 9.0 * (c.ts - t_go - lag), -150.0 - 9.0 * lag, 250.0 - 9.0 * lag)   # (the same path, 9 x lag m behind)
        c.R[n] = np.stack([x, np.zeros(c.n), np.full(c.n, 60.0)], axis=1)
        c.state[n] = "out"
        c.takeoff[n] = t_go - 60.0
        c.sorties[n] = [[t_go - 60.0, None]]
    c.chk.load(c.R)
    return a, b


def test_emergency_override_one_drone_stopped_across_anothers_path():
    """Review 2 item 1b's test: one drone stops for 5 s on a path another drone flies 8 s behind
    it. Without the override the follower flies into it; with it everyone stays >= R_SAFE and
    nobody is asked for more than 10 m/s."""
    res = {}
    for on in (False, True):
        c = fresh()
        c.c["override"] = on
        t_go = 440.0
        a, b = _two_in_trail(c, t_go, 8.0)
        assert c.chk.ok(b, c.R[b], c.i(t_go), c.i(t_go + 80.0), radio=False, fence=False)[0]   # the plan itself is fine
        t_stop = t_go + 15.0
        res[on] = _fly_with_one_stopped(c, a, t_stop, 5.0, t_stop + 50.0) + (c.metrics.get("overrides", 0), c.pending, b)
    d_off, _v, n_off, _p, _b = res[False]
    d_on, v_on, n_on, _p, b = res[True]
    assert n_off == 0 and n_on >= 1                        # counted (iv)
    assert d_off < 20.0                                    # without the override the stop is a breach
    assert d_on >= 20.0                                    # with it everyone stays >= R_SAFE
    assert v_on <= 10.0 + 1e-6                             # and nobody is asked for more than 10 m/s


def test_override_keeps_the_old_track_as_a_ghost_until_confirmed():
    c = fresh()
    c.c["override"] = True
    t_go = 440.0
    a, b = _two_in_trail(c, t_go, 8.0)
    t = t_go + 20.0
    c.tick(t - 1.0, {})
    # the leader is heard standing 60 m ahead of the follower, far off its own track
    here = c.R[b][c.i(t)] + np.array((60.0, 0.0, 0.0))
    seq0 = c.seq[b]
    old = c.R[b].copy()
    out = c.tick(t, {a: {"t": t, "pos": tuple(here)}, b: {"t": t, "pos": tuple(c.R[b][c.i(t)])}})
    assert c.metrics.get("overrides", 0) == 1 and c.metrics["commit_violations"] == 0
    assert b in c.chk.ghosts and c.pending[b]["seq"] == seq0 + 1 == out[b]["seq"]
    i1 = c.i(t) + 1
    assert not np.allclose(c.R[b][i1:i1 + 12], old[i1:i1 + 12])           # the SENT part was replaced (the exception)
    assert np.allclose(out[b]["points"], c.R[b][c.i(t):c.i(t) + c.K])     # and goes out in this very tick's TRACK
    # until the follower confirms, a third drone is checked against BOTH its tracks: here the old one
    third = next(n for n in c.names if c.state[n] == "ground")
    cand = c.R[third].copy()
    k = i1 + 10                                                           # (5 s on: the old track is far ahead of the new)
    cand[i1:] = old[k] + np.array((0.0, 5.0, 0.0))                        # standing 5 m from where the OLD track passes
    ok, why = c.chk.ok(third, cand, k - 2, k + 3, radio=False, fence=False, flyable=False, ignore=(a,))
    assert not ok and "old track" in why
    c.tick(t + 1.0, {a: {"t": t + 1.0, "pos": tuple(here)},
                     b: {"t": t + 1.0, "pos": tuple(c.R[b][c.i(t + 1.0)]), "track_seq": seq0 + 1}})
    assert b not in c.chk.ghosts                                          # confirmed: the old track is gone
