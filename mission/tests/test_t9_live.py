"""D67 (T9 Review 12): the live planner (mission/live_plan.py) - lag along the planned track, the
time warp of a PACE, the check before a speed-up, and one GCS cycle from its neighbour table."""
import json
import math

import numpy as np
import pytest

from mission.agents.base import NeighbourTable
from mission.live_plan import LiveCfg, LivePlanner, Reference, TRANSIT_STATES

D56 = "runs/swap_plans/design/d56.json"


class _Log:
    def __init__(self):
        self.events = []

    def event(self, t, kind, **kw):
        self.events.append((t, kind, kw))


def _cfg():
    from mission.settings import load_config, load_params
    from mission.swaps import apply_inflight_layers
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    apply_inflight_layers(cfg)
    params = load_params(cfg["params_file"])
    return cfg, params, kit_manifest(24)


@pytest.fixture(scope="module")
def ref():
    cfg, params, man = _cfg()
    data = json.load(open(D56))
    return Reference(data, cfg, params, man), cfg, params, data


class _Ref:
    """A tiny reference: one straight track on a 0.5 s grid from t = 0."""
    t0g, dtg, n = 0.0, 0.5, 4000
    gcs = (-365.0, 0.0, 0.0)

    def i_of(self, t):
        return (t - self.t0g) / self.dtg


def _planner(ref_obj, cfg=None, params=None):
    if cfg is None:
        cfg, params, _m = _cfg()
    return LivePlanner(ref_obj, cfg, params, _Log())


def test_warp_passes_a_planned_wait_when_behind_and_paces_moving_pieces():
    """A track: 20 s waiting at x = 0, then 100 m east at 5 m/s (20 s). A drone 10 s behind the plan,
    still at the waiting point: it leaves at once (no need to wait), and with PACE (10 m/s
    horizontal) covers the 100 m in about 10 s instead of 20."""
    r = _Ref()
    wait = np.zeros((40, 3)) + [0.0, 0.0, 50.0]
    move = np.stack([np.arange(1, 41) * 2.5, np.zeros(40), np.full(40, 50.0)], axis=1)
    xyz = np.concatenate([wait, move])
    lp = _planner(r)
    K = 61
    # the plan's now is 30 s (10 s into the move); the drone is at the waiting point (s* = 20 s)
    P0 = lp.warp(0, xyz, 20.0, 30.0, K, pace=False)
    P1 = lp.warp(0, xyz, 20.0, 30.0, K, pace=True)
    t_end0 = np.argmax(P0[:, 0] >= 99.9) * 0.5
    t_end1 = np.argmax(P1[:, 0] >= 99.9) * 0.5
    assert 19.0 <= t_end0 <= 21.0
    assert 9.5 <= t_end1 <= 11.5
    # on time (s* = tau): it waits as the plan does
    P2 = lp.warp(0, xyz, 5.0, 5.0, K, pace=True)
    assert P2[20, 0] == pytest.approx(0.0) and P2[30, 0] > 0.0


def test_pace_factor_ceilings():
    """Horizontal 9.5 -> 10; climb 5 -> 7; descent 5 -> 7; never above 10 m/s in 3D."""
    lp = _planner(_Ref())
    assert lp.pace_factor(9.5, 0.0) == pytest.approx(10.0 / 9.5)
    assert lp.pace_factor(0.0, 5.0) == pytest.approx(7.0 / 5.0)
    assert lp.pace_factor(0.0, -5.0) == pytest.approx(7.0 / 5.0)
    f = lp.pace_factor(7.0, 5.0)
    assert math.hypot(7.0 * f, 5.0 * f) <= 10.0 + 1e-9
    assert lp.pace_factor(0.0, 0.0) == 1.0


def test_check_refuses_a_speed_up_that_brings_a_pair_closer():
    """Two drones on one line: the speed-up would close on the drone ahead to 15 m (unchanged 30 m)."""
    lp = _planner(_Ref())
    K = 11
    other = np.stack([np.full(K, 100.0), np.zeros(K), np.full(K, 50.0)], axis=1)
    P_old = np.stack([np.full(K, 70.0), np.zeros(K), np.full(K, 50.0)], axis=1)
    P_new = P_old.copy()
    P_new[-1, 0] = 85.0
    why = lp.evaluate("a", P_new, P_old, {"a": P_old, "b": other}, None)
    assert why and why[0].startswith("separation")
    # a speed-up that stays clear is feasible; one that is already close but does NOT get closer too
    assert lp.evaluate("a", P_old, P_old, {"a": P_old, "b": other}, None) == []
    other2 = other.copy()
    other2[:, 0] = 80.0                                    # 10 m already, no closer with the change
    P_away = P_old.copy()
    P_away[:, 0] = 60.0
    assert lp.evaluate("a", P_away, P_old, {"a": P_old, "b": other2}, None) == []


def test_check_refuses_a_pad_clash_and_a_radio_cut():
    lp = _planner(_Ref())
    K = 5
    pad = (-356.0, -9.0)
    # the other drone low over a pad 12 m away for the whole horizon; we come down early with the PACE
    other = np.tile([-356.0, 3.0, 10.0], (K, 1))
    P_old = np.tile([-356.0, -9.0, 60.0], (K, 1))
    P_new = P_old.copy()
    P_new[2:, 2] = 15.0
    why = lp.evaluate("a", P_new, P_old, {"a": P_old, "b": other}, pad)
    assert any(w.startswith("pads") for w in why)
    # radio: the change takes us out of everyone's reach (beyond the hop limit) for 3 steps
    far = np.tile([300.0, 0.0, 50.0], (K, 1))
    near = np.tile([-300.0, 0.0, 50.0], (K, 1))
    P_cut = near.copy()
    P_cut[2:, 0] = 200.0
    why = lp.evaluate("a", P_cut, near, {"a": near, "b": far}, None)
    assert any(w.startswith("radio") for w in why)


def test_reference_rebuilds_every_job_track(ref):
    R, cfg, params, data = ref
    assert len(R.tracks) == 2 * len(data["jobs"])
    j = data["jobs"][0]
    i0, xyz = R.tracks[(j["num"], "tired")]
    # the tired drone's track starts where it works (at 20 m) and ends on its landing pad
    assert xyz[-1][0] == pytest.approx(j["land_pad"][0]) and xyz[-1][1] == pytest.approx(j["land_pad"][1])
    assert R.lines and all(a.shape[1] == 3 for a in R.lines.values())


def test_lag_from_the_position_on_the_planned_track(ref):
    """A tired drone 12 s behind its plan (at the point the plan had 12 s ago) has lag 12 s, and
    one exactly on the plan has lag 0."""
    R, cfg, params, data = ref
    lp = LivePlanner(R, cfg, params, _Log())
    j = dict(data["jobs"][0], status="handed", handover={"frm": data["jobs"][0]["tired"]})
    i0, xyz = R.tracks[(j["num"], "tired")]
    # a moving stretch of the trip home
    sp = np.linalg.norm(np.diff(xyz, axis=0), axis=1) / R.dtg
    k = int(np.argmax(sp > 4.0)) + 60
    t_k = R.t0g + (i0 + k) * R.dtg
    s, d = lp.match("x", j, "tired", xyz[k], t_k + 12.0)
    assert d < 1e-6 and (t_k + 12.0) - s == pytest.approx(12.0, abs=0.6)
    lp2 = LivePlanner(R, cfg, params, _Log())
    s, d = lp2.match("x", j, "tired", xyz[k], t_k)
    assert abs(t_k - s) <= 0.6


def test_one_gcs_cycle_paces_a_late_drone_home_and_stops_at_lag_below_1s(ref):
    """The GCS hears a tired drone on its trip home 15 s behind the plan: PACE on (logged, a PACE
    command for it); later heard on the plan: PACE off."""
    R, cfg, params, data = ref
    log = _Log()
    lp = LivePlanner(R, cfg, params, log)
    j0 = data["jobs"][0]
    j = dict(j0, status="handed", handover={"frm": j0["tired"]}, retime=0.0)
    i0, xyz = R.tracks[(j["num"], "tired")]
    sp = np.linalg.norm(np.diff(xyz, axis=0), axis=1) / R.dtg
    k = int(np.argmax(sp > 4.0)) + 60
    t_k = R.t0g + (i0 + k) * R.dtg
    sh = 7.0                                               # START came 7 s later than planned
    table = NeighbourTable(stale_after_s=3.0)
    v = (xyz[k + 1] - xyz[k]) / R.dtg

    def hear(now, p):
        table.update(j["tired"], {"seq": int(now * 10), "pos": tuple(p), "vel": tuple(v), "clock": now,
                                  "role": "surveyor", "slot": 0, "state": "home_corridor"}, now)

    now = t_k + sh + 15.0
    hear(now, xyz[k])
    st = lambda n: "home_corridor" if n == j["tired"] else None
    cmds = lp.cycle(now, sh, [j], table, st, {}, {})
    assert [c[0] for c in cmds] == [j["tired"]] and cmds[0][1]["on"] is True
    assert cmds[0][1]["h"] <= 10.0 and cmds[0][1]["up"] <= 7.0
    assert any(e[1] == "live_pace" and e[2]["on"] for e in log.events)
    # on the plan again 3 s later
    now2 = now + 3.0
    k2 = int(round(R.i_of(now2 - sh))) - i0
    hear(now2, xyz[k2])
    cmds = lp.cycle(now2, sh, [j], table, st, {}, {})
    assert cmds[-1][1]["on"] is False and lp.stats["pace_off"] == 1
    assert "home_corridor" in TRANSIT_STATES and LiveCfg(cfg, params).enabled


# ----- D69 step 1 (T9 Review 13): HOLD candidates --------------------------------------------------

def _climb_then_east():
    """Spare: on its pad (0, 0) at t = 0, climbs to 47 m at 5 m/s, then east at 9 m/s."""
    up = np.stack([np.zeros(20), np.zeros(20), np.minimum(np.arange(20) * 2.5, 47.0)], axis=1)
    east = np.stack([np.arange(1, 200) * 4.5, np.zeros(199), np.full(199, 47.0)], axis=1)
    return np.concatenate([up, east])


def _hover_then_descend(pad=(10.0, 20.0)):
    """Lander: hovers at 74 m over its pad until t = 5 s, then descends at 5 m/s onto it."""
    hover = np.tile([pad[0], pad[1], 74.0], (11, 1))
    down = np.stack([np.full(30, pad[0]), np.full(30, pad[1]), np.maximum(74.0 - np.arange(1, 31) * 2.5, 0.0)],
                    axis=1)
    return np.concatenate([hover, down, np.tile([pad[0], pad[1], 0.0], (200, 1))])


def test_warp_holds_at_the_gate_then_goes_on():
    lp = _planner(_Ref())
    xa = _climb_then_east()
    P = lp.warp(0, xa, 0.0, 0.0, 81, False, 0.0, 10.0)
    assert np.all(P[:20, 2] == 0.0)                         # on the pad for 10 s
    assert P[24, 2] == pytest.approx(lp.warp(0, xa, 0.0, 0.0, 81, False)[4, 2])


def _gates(lp, xa, xb):
    s_d = lp.descent_top(2, 0, xb, (10.0, 20.0))
    assert s_d == pytest.approx(5.0)
    return {"a": dict(j={"num": 1}, role="spare", i0=0, xyz=xa, s=0.0, tau=0.0, gate=("takeoff", 0.0),
                      state="ready", wait0=0.0),
            "b": dict(j={"num": 2}, role="tired", i0=0, xyz=xb, s=0.0, tau=0.0, gate=("descent", s_d),
                      state="pad_approach")}


def test_hold_clears_a_climb_crossing_a_descent_next_to_it_and_ends_when_not_needed():
    """The spare's climb (pad (0, 0)) and the lander's descent 22 m away cross heights at once:
    closer than R_SAFE + margin. One HOLD clears it (the cheapest by the weights: here 5 s for the
    lander over its pad). With waiting in the air made expensive, the spare waits on its pad
    instead. Once the lander is down, the spare's hold ends early."""
    xa, xb = _climb_then_east(), _hover_then_descend()
    K = 301

    def setup(w_lander):
        log = _Log()
        lp = LivePlanner(_Ref(), *_cfg()[:2], log)
        lp.lc.holds, lp.lc.hold_w_lander = True, w_lander
        P = {"a": lp.warp(0, xa, 0.0, 0.0, K, False, 0.0, 0.0), "b": lp.warp(0, xb, 0.0, 0.0, K, False, 5.0, 0.0)}
        return lp, log, P, _gates(lp, xa, xb)

    def closest(lp, P):
        d = np.linalg.norm(P["a"] - P["b"], axis=1)
        ok = (P["a"][:, 2] > lp.lc.air) & (P["b"][:, 2] > lp.lc.air)
        return d[ok].min() if ok.any() else np.inf

    lp, log, P, gates = setup(1.5)
    need = lp.lc.r_safe + lp.lc.margin
    assert closest(lp, P) < need                             # (the clash without a hold)
    lp.plan_holds(0.0, P, gates, K)
    assert len(lp.held) == 1 and closest(lp, P) >= need
    assert any(e[1] == "live_hold" for e in log.events)
    lp, log, P, gates = setup(10.0)                          # (air waiting expensive: the spare waits)
    lp.plan_holds(0.0, P, gates, K)
    assert list(lp.held) == ["a"] and lp.held["a"]["at"] == "takeoff" and lp.held["a"]["until"] > 0.0
    assert closest(lp, P) >= need
    # 10 s later, with the hold still running, the lander is no longer there (it landed elsewhere):
    # nothing to wait for, the hold ends at once
    t1 = 10.0
    assert lp.held["a"]["until"] > t1
    lp.last_cycle = t1
    gates["a"]["tau"] = t1
    P2 = {"a": lp.warp(0, xa, 0.0, t1, K, False, 0.0, lp.hold_left("a", "takeoff", t1))}
    lp.plan_holds(t1, P2, {"a": gates["a"]}, K)
    assert lp.held["a"]["until"] == pytest.approx(t1)
    assert [p for n, p in lp.commands() if p["cmd"] == "HOLD"][-1]["until"] == pytest.approx(t1)


def test_drone_gate_obeys_a_hold_only_before_the_recall():
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    t = {"now": 100.0}
    d = SimpleNamespace(gcs_hold=(130.0, "takeoff"), stop_after=None, mission_over=False, clock=lambda: t["now"])
    assert SwapDrone.gcs_held(d, "takeoff") == "GCS"
    assert SwapDrone.gcs_held(d, "descent") is None
    t["now"] = 131.0
    assert SwapDrone.gcs_held(d, "takeoff") is None
    t["now"] = 120.0
    d.stop_after = 125.0                                     # (recalled: the end's own rules)
    assert SwapDrone.gcs_held(d, "takeoff") is None


def _d56_overrides():
    """The settings d56 is flown with (tools/t9loop/batches/b024.yaml), so verify() passes it."""
    import yaml
    from mission.run import apply_overrides
    from mission.settings import load_config, load_params
    from mission.swaps import apply_inflight_layers
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    apply_overrides(cfg, list(yaml.safe_load(open("tools/t9loop/batches/b024.yaml"))["set"]))
    apply_inflight_layers(cfg)
    return cfg, load_params(cfg["params_file"]), kit_manifest(24)


def test_live_check_agrees_with_verify_on_the_designed_plan():
    """D69 (Review 13): the live planner's separation rule (airborne_dists) and verify()'s agree on
    the same plan. The whole of d56 as verify() builds it (working places with the jobs' own tracks
    standing in, every track): the same closest pair at the same distance, and both say whether it
    keeps R_SAFE + the plan margin. Then one spare 20 s late: verify()'s check and ours both flag it."""
    from mission.live_plan import pair_min
    cfg, params, man = _d56_overrides()
    R = Reference(json.load(open(D56)), cfg, params, man)
    sp, jobs = R.sp, R.jobs
    lp = LivePlanner(R, cfg, params, _Log())

    def both():
        fc = sp.full_check(jobs)["separation"]
        g = sp.grid
        i0, i1 = g.i(sp.t0), g.n
        A = np.concatenate([sp.workers(i0, i1, sp.last_windows, sp.last_skips)] +
                           [sp._track_slice(tr, i0, i1)[:, None, :] for tr in sp.last_tracks], axis=1)
        d, *_ = pair_min(A, lp.lc.air)
        return fc, d

    fc, d = both()
    assert R.checks["separation"]["pass"]
    assert d == pytest.approx(fc["min_m"], abs=0.01)
    assert (d >= lp.lc.r_safe + lp.lc.margin - 1e-6) == fc["planned_margin_ok"]
    # one spare's whole flight 20 s later than designed: both checks now see a closer pair
    k = next(i for i, tr in enumerate(sp.last_tracks) if tr.what == "spare" and sp.last_tracks[i].i0 > 2000)
    sp.last_tracks[k].i0 += 40
    fc2, d2 = both()
    assert d2 == pytest.approx(fc2["min_m"], abs=0.01)
    assert (d2 >= lp.lc.r_safe + lp.lc.margin - 1e-6) == fc2["planned_margin_ok"]


def test_spare_waits_for_a_hold_that_arrives_just_after_its_job():
    """T9-177 (b025): the GCS's HOLD reaches a spare ~0.5-1 s after its JOB, while it claims its take-off.
    The spare must still obey it: it listens hold_listen_s, gives its claim back and waits at the gate."""
    import threading
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    t = {"now": 100.0}
    ev = []
    d = SimpleNamespace(job={"num": 1}, gcs_hold=None, stop_after=None, mission_over=False, pad=(0.0, 0.0),
                        extra={}, stop_event=threading.Event(), hold_listen_s=2.5, name="uav_1",
                        sc=SimpleNamespace(overhead=1.0, out_alt=45.0, climb=5.0, recall_no_late_launch=True),
                        clock=lambda: t["now"], log=SimpleNamespace(event=lambda *a, **k: ev.append(a[1])))
    d.gcs_held = lambda at: SwapDrone.gcs_held(d, at)
    d.column_conflict = lambda *a, **k: None
    d.pad_low_busy = lambda *a, **k: None

    def tick():
        t["now"] += 0.1
        if t["now"] >= 100.8 and d.gcs_hold is None:       # (the HOLD arrives 0.8 s after the JOB)
            d.gcs_hold = (130.0, "takeoff")
    d.poll = lambda: None
    d.wait_tick = tick

    def claim():
        for _ in range(15):                                  # (the 1.5 s claim)
            tick()
        return True
    d.claim_takeoff = claim
    d._guarded_takeoff = lambda: t["now"]
    assert SwapDrone.take_off(d) >= 130.0
    assert "takeoff_wait" in ev
    d.gcs_hold, t["now"] = None, 200.0                       # (no HOLD: off after the listen, not later)
    d.wait_tick = lambda: t.__setitem__("now", t["now"] + 0.1)
    assert SwapDrone.take_off(d) == pytest.approx(202.5, abs=0.11)


def test_hold_counts_the_braking_distance_at_the_closing_speed():
    """T9-179 (b026 s1): a spare climbing at 5 m/s from a pad 6 m from one where a lander hovers at
    74 m comes within 27.7 m of it - clear of R_SAFE + margin (24 m) standing still, but inside the
    drones' own hold limit at that closing speed (~33 m: each then waited for the other for 2,900 s).
    With hold_brake the planner keeps the spare on its pad until the lander is down; without, not."""
    pad = (6.0, 0.0)
    hover = np.tile([pad[0], pad[1], 74.0], (81, 1))                  # (40 s over its pad)
    down = np.stack([np.full(30, pad[0]), np.full(30, pad[1]), np.maximum(74.0 - np.arange(1, 31) * 2.5, 0.0)],
                    axis=1)
    xb = np.concatenate([hover, down, np.tile([pad[0], pad[1], 0.0], (200, 1))])
    xa = _climb_then_east()
    K = 301

    def run(brake):
        lp = LivePlanner(_Ref(), *_cfg()[:2], _Log())
        lp.lc.holds, lp.lc.hold_brake = True, brake
        s_d = lp.descent_top(2, 0, xb, pad)
        P = {"a": lp.warp(0, xa, 0.0, 0.0, K, False, 0.0, 0.0), "b": lp.warp(0, xb, 0.0, 0.0, K, False, s_d, 0.0)}
        gates = {"a": dict(j={"num": 1}, role="spare", i0=0, xyz=xa, s=0.0, tau=0.0, gate=("takeoff", 0.0),
                           state="ready", wait0=0.0),
                 "b": dict(j={"num": 2}, role="tired", i0=0, xyz=xb, s=0.0, tau=0.0, gate=("descent", s_d),
                           state="pad_approach")}
        lp.plan_holds(0.0, P, gates, K)
        return lp, P

    lp, P = run(False)
    assert not any(h["until"] > 0.0 for h in lp.held.values())     # (24 m kept: no hold)
    lp, P = run(True)
    assert lp.held["a"]["at"] == "takeoff" and lp.held["a"]["until"] >= 40.0
    d = np.linalg.norm(P["a"] - P["b"], axis=1)
    ok = (P["a"][:, 2] > lp.lc.air) & (P["b"][:, 2] > lp.lc.air)
    assert not ok.any() or d[ok].min() >= 33.0                     # (the spare climbs once it is down)


def test_gcs_never_books_a_pad_a_tired_drone_is_still_flying_home_to():
    """T9-180 (b026 s9): drone 15 was flying home to (-356, -9) (its job already "done") when the GCS
    gave the same pad to drone 20; 15 landed first and 20 hovered over it for 2,340 s."""
    from types import SimpleNamespace
    from mission.agents.swap_gcs import SwapGcs
    states = {"d15": "riding_home", "d20": "on_station", "d9": "ready"}
    g = SimpleNamespace(_end=None, lost=set(), jobs=[{"status": "done", "handover": {"frm": "d15"}}],
                        pad_now={"d15": (-356.0, -9.0), "d9": (-362.0, 9.0), "d20": (-300.0, 0.0)},
                        st=lambda n: states[n])
    pad = SwapGcs._landing_pad(g, {"land_pad": [-356.0, -9.0]}, "d20")
    assert pad != (-356.0, -9.0) and pad != (-362.0, 9.0)
    states["d15"] = "sweeping"                                       # (gone back to work: the pad is free)
    assert SwapGcs._landing_pad(g, {"land_pad": [-356.0, -9.0]}, "d20") == (-356.0, -9.0)


def test_t9_184_no_hold_for_braking_room_past_a_climbs_end_beside_a_still_lander():
    """T9-184 (the drones' T9-181 rule in the planner): a spare that only climbs to 45 m over its pad
    and stays, 29.6 m below-beside a lander hovering at 74 m over a pad 6 m away (40 s, then it flies off). The closing speed
    near the climb's top puts the braking limit at ~34 m (T9-179 holds the spare), but the climb
    ends 29.6 m away - the drones' own hold no longer fires there (T9-181), so neither may the
    planner (hold_leg_end). A climb that goes ON toward the lander (T9-179's case) is still held."""
    pad = (6.0, 0.0)
    hover = np.tile([pad[0], pad[1], 74.0], (81, 1))                 # (40 s, then away west at 74 m:
    away = np.stack([pad[0] - np.arange(1, 251) * 4.5, np.full(250, pad[1]), np.full(250, 74.0)], axis=1)
    xb = np.concatenate([hover, away])                                # its gate, for the test, is "descent")
    up = np.stack([np.zeros(19), np.zeros(19), np.minimum(np.arange(19) * 2.5, 45.0)], axis=1)
    stay = np.concatenate([up, np.tile([0.0, 0.0, 45.0], (300, 1))])
    K = 301

    def run(xa, leg_end):
        lp = LivePlanner(_Ref(), *_cfg()[:2], _Log())
        lp.lc.holds, lp.lc.hold_brake, lp.lc.hold_leg_end = True, True, leg_end
        s_d = 40.0
        P = {"a": lp.warp(0, xa, 0.0, 0.0, K, False, 0.0, 0.0), "b": lp.warp(0, xb, 0.0, 0.0, K, False, s_d, 0.0)}
        gates = {"a": dict(j={"num": 1}, role="spare", i0=0, xyz=xa, s=0.0, tau=0.0, gate=("takeoff", 0.0),
                           state="ready", wait0=0.0),
                 "b": dict(j={"num": 2}, role="tired", i0=0, xyz=xb, s=0.0, tau=0.0, gate=("descent", s_d),
                           state="pad_approach")}
        lp.plan_holds(0.0, P, gates, K)
        return lp

    held = lambda lp: any(h["until"] > 0.0 for h in lp.held.values())
    assert held(run(stay, False))                    # (T9-179 alone: held for braking it never needs)
    assert not held(run(stay, True))
    assert run(_climb_then_east(), True).held["a"]["until"] >= 40.0   # (going on toward it: still held)
