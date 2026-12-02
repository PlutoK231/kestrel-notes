"""T9 Review 8 / D63: the end of the mission (mission/swap_end.py)."""
import math

from mission.swap_end import end_decisions, pair_pads, radio_hops, wave_clear_s, wave_order

CAP = 0.9 * 20 * 60.0                       # 1080 s (plan_fraction x T_MAX_BATTERY)
GAP, TRIP, LAG, RES = 25.0, 240.0, 2.0, 60.0


def _order(n_lanes=9, n_relays=4):
    line = [("surveyor", i, f"s{i}") for i in range(n_lanes - 1, -1, -1)]
    rel = [("relay", k, f"r{k}") for k in range(n_relays - 1, -1, -1)]
    return line + rel


def _land_rel(order):
    """Formation landing times after the end: 25 s apart, 120 s trip."""
    return {(k, p): 120.0 + 25.0 * i for i, (k, p, _h) in enumerate(order)}


def _decide(now, open_jobs, takeoff, order=None):
    order = order or _order()
    return end_decisions(now, order, open_jobs, takeoff, _land_rel(order), CAP, GAP, TRIP, LAG, RES)


def test_wave_clear_model():
    assert wave_clear_s(0, GAP, TRIP, LAG) == 0.0
    assert wave_clear_s(1, GAP, TRIP, LAG) == LAG + TRIP
    assert wave_clear_s(3, GAP, TRIP, LAG) == LAG + 2 * GAP + TRIP


def test_surveyor_back_when_the_tired_drone_can_wait():
    """Lane 8 lands first in the trickle (120 s); one spare out -> wave 242 s; need 242 + 120 + 60
    = 422 s. A tired drone with 500 s left waits: its spare goes back (first wave)."""
    now = 2000.0
    fresh = {f"s{i}": now for i in range(9)} | {f"r{k}": now for k in range(4)}
    tk = dict(fresh, s8=now + 500.0 - CAP)
    d = _decide(now, [{"num": 26, "kind": "surveyor", "pos": 8, "spare": "x1", "status": "sent", "spare_up": True,
                       "tired": "s8"}], tk)
    (r,) = d["jobs"]
    assert r["branch"] == "back" and r["left_s"] == 500.0 and r["need_s"] == 422.0
    assert d["wave"] == ["x1"]


def test_surveyor_finish_when_the_tired_drone_cannot_wait():
    """The same with 400 s left (< 422 s): the swap is finished, the TIRED drone goes home first."""
    now = 2000.0
    fresh = {f"s{i}": now for i in range(9)} | {f"r{k}": now for k in range(4)}
    tk = dict(fresh, s8=now + 400.0 - CAP)
    d = _decide(now, [{"num": 26, "kind": "surveyor", "pos": 8, "spare": "x1", "status": "sent", "spare_up": True,
                       "tired": "s8"}], tk)
    (r,) = d["jobs"]
    assert r["branch"] == "finish"
    assert d["wave"] == ["s8"]


def test_reserve_is_at_least_60_s_and_later_places_need_more():
    """A place later in the trickle needs its later landing: lane 0 lands 8 x 25 s after lane 8."""
    now = 2000.0
    fresh = {f"s{i}": now for i in range(9)} | {f"r{k}": now for k in range(4)}
    tk = dict(fresh, s0=now + 500.0 - CAP)
    d = _decide(now, [{"num": 22, "kind": "surveyor", "pos": 0, "spare": "x1", "status": "sent", "spare_up": True,
                       "tired": "s0"}], tk)
    assert d["jobs"][0]["need_s"] == 242.0 + 120.0 + 8 * 25.0 + 60.0
    assert d["jobs"][0]["branch"] == "finish"


def test_handed_and_grounded_jobs():
    """A job already handed over keeps going (its relieved drone is in the first wave); a job whose
    spare is still on its pad is cancelled (nobody goes)."""
    now = 2000.0
    tk = {f"s{i}": now for i in range(9)} | {f"r{k}": now for k in range(4)}
    d = _decide(now, [{"num": 1, "kind": "surveyor", "pos": 3, "spare": "x1", "status": "handed", "spare_up": True,
                       "tired": "old3"},
                      {"num": 2, "kind": "surveyor", "pos": 5, "spare": "x2", "status": "sent", "spare_up": False,
                       "tired": "s5"}], tk)
    b = {r["num"]: r["branch"] for r in d["jobs"]}
    assert b == {1: "handed", 2: "grounded"}
    assert d["wave"] == ["old3"]


def test_relay_job_never_swaps_after_the_end():
    """Relays: no swap after mission completion - a relay job's spare always goes back."""
    now = 2000.0
    tk = {f"s{i}": now for i in range(9)} | {f"r{k}": now for k in range(4)}
    d = _decide(now, [{"num": 9, "kind": "relay", "pos": 2, "spare": "x9", "status": "sent", "spare_up": True,
                       "tired": "r2"}], tk)
    assert d["jobs"][0]["branch"] == "back" and d["wave"] == ["x9"]
    assert d["relays_home"] == [] and d["relays_front"] == []


def test_relay_that_cannot_last_goes_home_and_the_chain_respaces_to_3():
    """A relay that cannot last goes home in the first wave (the GCS takes it off the roster: the
    other three re-space, D50)."""
    now = 2000.0
    tk = {f"s{i}": now for i in range(9)} | {f"r{k}": now for k in range(4)}
    tk["r1"] = now + 300.0 - CAP
    d = _decide(now, [], tk)
    assert d["relays_home"] == ["r1"] and d["relays_front"] == []
    assert d["wave"] == ["r1"]
    assert d["wave_s"] == wave_clear_s(1, GAP, TRIP, LAG)


def test_second_relay_that_cannot_last_goes_first_among_the_relays():
    """A second relay that cannot last is not sent home (the chain would drop to 2): it moves to
    the front of the relays' turn in the trickle."""
    now = 2000.0
    tk = {f"s{i}": now for i in range(9)} | {f"r{k}": now for k in range(4)}
    tk["r1"] = now + 300.0 - CAP
    tk["r0"] = now + 300.0 - CAP
    d = _decide(now, [], tk)
    # order: relays far to near (r3, r2, r1, r0): r1 is met first
    assert d["relays_home"] == ["r1"] and d["relays_front"] == ["r0"]


def test_other_short_holders_are_reported():
    now = 2000.0
    tk = {f"s{i}": now for i in range(9)} | {f"r{k}": now for k in range(4)}
    tk["s2"] = now + 200.0 - CAP
    d = _decide(now, [], tk)
    assert [s[:3] for s in d["short"]] == [("surveyor", 2, "s2")]


def test_wave_order_far_first_but_never_someones_only_link():
    """b014 s6 (T9-130): 17 and 14 waited at the corridor exit, 14 heard only through 17. The far
    one (14) goes first; 17, its only link, goes after."""
    gcs = (0.0, 0.0, 0.0)
    pos = {"17": (80.0, 0.0, 30.0), "14": (160.0, 0.0, 30.0), "r0": (60.0, 60.0, 20.0)}
    assert radio_hops(gcs, pos, 95.0) == {"17": 1, "r0": 1, "14": 2}
    assert wave_order(["17", "14"], pos, gcs, 95.0) == ["14", "17"]
    # a candidate that is someone's only link goes after the free ones even when it is further out
    pos2 = {"a": (80.0, 0.0, 30.0), "b": (160.0, 0.0, 30.0), "c": (40.0, 40.0, 30.0)}
    assert wave_order(["a", "c"], pos2, gcs, 95.0) == ["c", "a"]


def test_pair_pads_keeps_neighbours_in_the_order_apart():
    grid = [(x, y) for x in (-356.0, -362.0, -368.0, -374.0) for y in (-15.0, -9.0, -3.0, 3.0, 9.0, 15.0)]
    order = [f"p{i}" for i in range(13)]
    pads, paired = pair_pads(order, grid, 24.0)
    assert paired and len(set(pads.values())) == 13
    seq = [pads[n] for n in order]
    assert all(math.dist(a, b) >= 24.0 - 1e-9 for a, b in zip(seq, seq[1:]))
    # the home columns first (1, 2, 5, 6 = y -15, -9, 9, 15)
    assert sum(p[1] in (-15.0, -9.0, 9.0, 15.0) for p in seq) >= 12
    assert pair_pads(order, grid[:5], 24.0) is None


# ----- the GCS's end phase on a stub (the log call, decisions, roster, pads, the first wave) -------
class _Log:
    def __init__(self):
        self.ev = []

    def event(self, t, kind, **kw):                 # (the RunLog signature: kind is positional)
        self.ev.append((kind, kw))


def _stub_gcs():
    from types import SimpleNamespace
    from mission.agents.swap_gcs import SwapGcs
    from mission.swaps import SwapCfg
    from mission.settings import load_config, load_params
    cfg = load_config()
    params = load_params(cfg["params_file"])
    g = object.__new__(SwapGcs)
    g.name, g.k, g.team, g.cfg, g.params = "GCS", 1, None, cfg, params
    g.mcfg = cfg["mission"]
    g.sc = SwapCfg(cfg, params)
    g.log = _Log()
    g.lost = {}
    g.extra, g.roster_v = {}, 1
    g.lanes = {i: f"s{i}" for i in range(9)}
    g.relays = {k: f"r{k}" for k in range(4)}
    grid = [(x, y) for x in (-356.0, -362.0, -368.0, -374.0) for y in (-15.0, -9.0, -3.0, 3.0, 9.0, 15.0)]
    names = [f"s{i}" for i in range(9)] + [f"r{k}" for k in range(4)] + [f"x{i}" for i in range(11)]
    g.drones = names
    g.formation = names[:13]          # (T7r2's own attribute: a list - must not hide our method)
    g.plan = SimpleNamespace(spawn_pads=dict(zip(names, grid)), pad_sep_m=24.0, gcs_xyz=(-370.0, 0.0, 0.0))
    g.pad_now = dict(g.plan.spawn_pads)
    g.home_pad = {}
    states = {n: "waiting_home" for n in names[:13]}
    states.update({n: "ready" for n in names[13:]})
    g._states = states
    g.st = lambda n: g._states.get(n)
    g.sent = []
    g.command = lambda key, payload, now: g.sent.append(payload)
    g.table = SimpleNamespace(get=lambda n: SimpleNamespace(x=-300.0, y=0.0, z=45.0))
    g._end = None
    now = 2000.0
    g.real_takeoff = {n: now - 100.0 for n in names}
    g._end_land_rel = lambda t: {(k, p): 120.0 + 25.0 * i for i, (k, p, _h) in enumerate(g.formation_order())}
    return g, now


def test_gcs_end_phase_decides_logs_and_sends_the_first_wave():
    g, now = _stub_gcs()
    cap = g.cfg["mission"]["plan_fraction"] * g.params["T_MAX_BATTERY"] * 60.0
    g.real_takeoff["s6"] = now + 200.0 - cap          # cannot wait: finish
    g.real_takeoff["r1"] = now + 200.0 - cap          # a relay that cannot last: home, chain to 3
    g._states["x1"] = "riding_out"                    # job 25: lane 6 (finish)
    g._states["x2"] = "waiting_home"                  # job 26: lane 8 (back: it waits at the exit)
    g.jobs = [{"num": 25, "kind": "surveyor", "pos": 6, "spare": "x1", "status": "sent"},
              {"num": 26, "kind": "surveyor", "pos": 8, "spare": "x2", "status": "sent"},
              {"num": 27, "kind": "surveyor", "pos": 3, "spare": "x3", "status": "sent"}]   # x3 on its pad
    g._end_phase(now)
    kinds = [k for k, _ in g.log.ev]
    assert kinds.count("end_decision") == 3 and "end_summary" in kinds
    br = {kw["num"]: kw["branch"] for k, kw in g.log.ev if k == "end_decision"}
    assert br == {25: "finish", 26: "back", 27: "grounded"}
    assert all("job_kind" in kw for k, kw in g.log.ev if k == "end_decision")
    assert 1 not in g.relays and len(g.relays) == 3       # relay 1 off the roster: re-spaces to 3
    ends = {(p["num"], p["branch"]) for p in g.sent if p.get("cmd") == "END"}
    assert ends == {(25, "finish"), (26, "back")}
    # the first wave: x2 (waiting) goes now, r1 only after the chain had time to re-space
    go = [kw["drone"] for k, kw in g.log.ev if k == "end_wave_go"]
    assert go == ["x2"]
    grants = [p for p in g.sent if p.get("cmd") == "GRANT" and p.get("what") == "home"]
    assert grants and grants[-1]["phase"] == "wave" and grants[-1]["to"] == ["x2"]
    d = g._end
    assert len(d["form_pads"]) == 12 and g.home_pad["x2"] not in d["form_pads"].values()   # (12: r1 left)
    # the formation waits: a finishing swap is not in place yet
    assert not g._end_wave_done(now + 1.0)


# ----- Review 8 item 1 (run time): the radio leash ----------------------------------------------
def _leash_drone(x, y, vx=0.0, vy=0.0, heard=None):
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    from mission.swaps import SwapCfg
    from mission.settings import load_config, load_params
    cfg = load_config()
    params = load_params(cfg["params_file"])
    d = object.__new__(SwapDrone)
    d.name, d.state, d.lost = "me", "riding_out", set()
    d.sc = SwapCfg(cfg, params)
    d.fcfg = cfg["fleet"]
    d.plan = SimpleNamespace(gcs_xyz=(-370.0, 0.0, 0.0))
    d.log = _Log()
    d.clock = lambda: 1000.0
    tel = SimpleNamespace(x=x, y=y, z=47.0, vx=vx, vy=vy)
    d.drone = SimpleNamespace(telemetry=lambda: tel)
    heard = heard or {}
    d.table = SimpleNamespace(names=lambda: list(heard),
                              get=lambda n: SimpleNamespace(x=heard[n][0], y=heard[n][1], z=heard[n][2], recv_t=999.5))
    return d


def test_radio_leash_holds_a_rider_before_it_leaves_the_chain():
    """b015 s2, 1,190 s: spare 4 riding out at (-240, 9, 47) was 102 m from relays 14 (-325, -39)
    and 17 (-286, -78), the GCS 139 m away: cut off for 2.5 s. One step earlier, at (-250, 0), it
    still had relay 14 (92 m): the leash holds it there."""
    relays = {"14": (-325.3, -39.0, 20.0), "17": (-285.6, -78.0, 20.0)}
    d = _leash_drone(-262.0, 2.0, vx=9.0, heard=relays)
    out = d.radio_leash(-240.0, 9.4, 47.0, (9.0, 0.0, 0.0))
    assert out is not None and out[3] == (0.0, 0.0, 0.0)
    assert [k for k, _ in d.log.ev] == ["radio_leash"] and d.log.ev[0][1]["why"] == "hold"
    # a target still within reach of a connected drone: unchanged
    d2 = _leash_drone(-300.0, 0.0, heard=relays)
    assert d2.radio_leash(-290.0, 0.0, 47.0, (0.0, 0.0, 0.0)) is None


def test_radio_leash_brings_a_cut_off_drone_back_toward_the_chain():
    relays = {"14": (-325.3, -39.0, 20.0)}
    d = _leash_drone(-200.0, 0.0, heard=relays)            # 133 m from relay 14: cut off already
    x, y, z, v = d.radio_leash(-150.0, 0.0, 47.0, (5.0, 0.0, 0.0))
    assert x < -200.0 and y < 0.0 and z == 47.0                # toward relay 14, at our own height
    assert d.log.ev[-1][1]["why"] == "back"


def test_radio_leash_only_in_transit_and_switchable():
    relays = {"14": (-325.3, -39.0, 20.0)}
    d = _leash_drone(-200.0, 0.0, heard=relays)
    d.state = "sweeping"                                     # the line itself is never leashed
    assert d.radio_leash(-150.0, 0.0, 47.0, None) is None
    d.state = "riding_out"
    d.sc.radio_leash = False
    assert d.radio_leash(-150.0, 0.0, 47.0, None) is None


# ----- timing feedback: the planner's trip-home extra travels with a saved schedule --------------
def test_home_extra_is_read_and_saved_schedules_keep_their_own():
    from mission.swap_plan import schedule_home_extra
    from mission.swaps import SwapCfg
    from mission.settings import load_config, load_params
    cfg = load_config()
    params = load_params(cfg["params_file"])
    assert schedule_home_extra({}) == 0.0                    # plans made before: none
    assert schedule_home_extra({"home_extra_s": 45}) == 45.0
    cfg["swaps"] = dict(cfg["swaps"], timing={"home_extra_s": 30.0})
    assert SwapCfg(cfg, params).home_extra_s == 30.0


def test_gcs_finish_handover_never_sends_the_relieved_drone_a_go_home():
    """e005 (all 4 runs): the relieved drone of a finished swap was put in the first wave's slot list,
    and the re-send of GO HOME to listed drones still "waiting_home" gave it its OLD pad (a parked
    drone was on it); it waited over that pad until the first wave's time-out."""
    g, now = _stub_gcs()
    cap = g.cfg["mission"]["plan_fraction"] * g.params["T_MAX_BATTERY"] * 60.0
    g.real_takeoff["s6"] = now + 200.0 - cap
    g._states["x1"] = "riding_out"
    g.jobs = [{"num": 25, "kind": "surveyor", "pos": 6, "spare": "x1", "status": "sent", "land_pad": (-356.0, -15.0)}]
    g._hand_over = lambda j, t: j.update(status="handed", handover={"frm": "s6", "to": "x1", "land_pad": [-362.0, 3.0]})
    g._end_phase(now)
    g._states["x1"] = "in_place"                       # the finish is in place: hand over
    g._end_phase(now + 30.0)
    assert g.jobs[0]["status"] == "handed"
    g.sent.clear()
    g._end_phase(now + 31.0)                           # s6 still says "waiting_home" for a moment
    assert not [p for p in g.sent if p.get("cmd") == "GRANT" and "s6" in p.get("to", ())]


# ----- T9-141 (Review 9 item 5): a lander is not held by a take-off from a pad the plan pairs with it -------
def test_t9_141_departure_block_uses_the_column_limit():
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    from mission.swaps import SwapCfg
    from mission.settings import load_config, load_params
    cfg = load_config()
    params = load_params(cfg["params_file"])
    d = object.__new__(SwapDrone)
    d.name, d.lost = "me", set()
    d.sc = SwapCfg(cfg, params)
    d.sc.r_safe = 21.0                          # (the run-time buffer of 1 m, as in a run)
    d.sc.runtime_buffer_m, d.sc.column_limit_extra_m = 1.0, 3.5
    d.mcfg = cfg["mission"]
    d.fcfg = cfg["fleet"]
    d.home_pad = (-356.0, 15.0)
    d.clock = lambda: 100.0
    d.pad_occupant = lambda pad: None
    d.column_conflict = lambda *a, **k: None
    heard = {"sp": SimpleNamespace(x=-356.0, y=-9.7, z=10.0, recv_t=99.5, state="taking_off")}   # 24.7 m away
    d.table = SimpleNamespace(names=lambda: list(heard), get=lambda n: heard[n])
    assert d.descent_busy(74.0) is None          # 24.7 m >= 23.5 m: the plan's pair, no wait (was 25 m: wait)
    heard["sp"].y = -4.0                         # 19 m away: not a pair - wait as before
    assert d.descent_busy(74.0) == "sp"
    d.sc.depart_block_at_column_limit = False
    heard["sp"].y = -9.7
    assert d.descent_busy(74.0) == "sp"          # (switch off: the old 25 m)


def test_t9_147_relay_leaves_only_when_the_chain_holds_without_it():
    """e007 s2/s4: the relay that could not last left before the chain had re-spaced; everything
    beyond it lost its radio path. It may go only when every airborne drone still reaches the GCS
    without it; else, after end_relay_stay_s, it stays and goes first among the relays."""
    from types import SimpleNamespace
    g, now = _stub_gcs()
    cap = g.cfg["mission"]["plan_fraction"] * g.params["T_MAX_BATTERY"] * 60.0
    g.real_takeoff["r1"] = now + 200.0 - cap
    g.jobs = []
    # a chain along x: GCS (-370) - r0 - r1 - r2 - r3 - line; every hop 80 m: without r1 a 160 m hole
    xs = {"r0": -290.0, "r1": -210.0, "r2": -130.0, "r3": -50.0}
    xs.update({f"s{i}": 20.0 + 5.0 * i for i in range(9)})
    g.table = SimpleNamespace(get=lambda n: SimpleNamespace(x=xs.get(n, -360.0), y=0.0, z=20.0))
    g._end_phase(now)
    assert g._end["relays_home"] == ["r1"] and 1 not in g.relays
    g._end_phase(now + 60.0)                               # re-space time over, but the chain would break
    assert not [kw for k, kw in g.log.ev if k == "end_wave_go" and kw["drone"] == "r1"]
    g._end_phase(now + 130.0)                              # still no path without it: it stays
    assert g._end["relays_home"] == [] and g._end["relays_front"][0] == "r1" and g.relays[1] == "r1"
    # the other case: the three have re-spaced (60 m hops without r1): it may go
    g2, now = _stub_gcs()
    g2.real_takeoff["r1"] = now + 200.0 - cap
    g2.jobs = []
    xs2 = {"r0": -290.0, "r2": -210.0, "r3": -130.0, "r1": -250.0}
    xs2.update({f"s{i}": -50.0 + 5.0 * i for i in range(9)})
    g2.table = SimpleNamespace(get=lambda n: SimpleNamespace(x=xs2.get(n, -360.0), y=0.0, z=20.0))
    g2._end_phase(now)
    g2._end_phase(now + 40.0)
    assert [kw["drone"] for k, kw in g2.log.ev if k == "end_wave_go"] == ["r1"]


# ----- T9-152 / T9-153 (b018: the first full-length runs with the D63 end) ---------------------------------
def test_t9_152_a_relay_relieved_earlier_in_the_mission_still_goes_home_in_the_first_wave():
    """b018 s8: relay 3's drone had been relieved as a surveyor 830 s before the end, landed, and flown
    out again as the relay. The first wave skipped every drone that was ever relieved, so it waited for
    GO HOME until the 900 s time-out. Only a handover since its last take-off counts."""
    from types import SimpleNamespace
    g, now = _stub_gcs()
    cap = g.cfg["mission"]["plan_fraction"] * g.params["T_MAX_BATTERY"] * 60.0
    g.real_takeoff["r1"] = now + 200.0 - cap               # cannot last: home in the first wave
    # job 9 (long done): r1 was relieved from lane 2 BEFORE its present flight began
    g.jobs = [{"num": 9, "kind": "surveyor", "pos": 2, "spare": "x5", "status": "done",
               "handed_t": g.real_takeoff["r1"] - 300.0, "handover": {"frm": "r1", "to": "x5"}}]
    xs = {"r0": -290.0, "r2": -210.0, "r3": -130.0, "r1": -250.0}     # (the chain holds without r1)
    xs.update({f"s{i}": -50.0 + 5.0 * i for i in range(9)})
    g.table = SimpleNamespace(get=lambda n: SimpleNamespace(x=xs.get(n, -360.0), y=0.0, z=20.0))
    g._end_phase(now)
    g._end_phase(now + 40.0)
    assert [kw["drone"] for k, kw in g.log.ev if k == "end_wave_go"] == ["r1"]
    # ... and a handover of THIS flight still keeps a drone out of the wave's queue (e003 s1/s4)
    g2, now = _stub_gcs()
    g2.real_takeoff["r1"] = now + 200.0 - cap
    g2.jobs = [{"num": 9, "kind": "surveyor", "pos": 2, "spare": "x5", "status": "done",
                "handed_t": now - 5.0, "handover": {"frm": "r1", "to": "x5"}}]
    g2.table = g.table
    g2._end_phase(now)
    g2._end_phase(now + 40.0)
    assert not [kw for k, kw in g2.log.ev if k == "end_wave_go"]


def test_t9_153_go_home_after_the_end_carries_the_gate_order():
    """b018 s8: at the pad gates the earlier-sent drone goes first, by "home_rank" - which only an
    in-mission relief set. Drone 7 (relieved once, an old job's number) and drone 15 (never relieved,
    no number) each waited for the other for 1,030 s. Every GO HOME after the end now carries the
    order, above every job number."""
    from types import SimpleNamespace
    from mission.agents import swap as swap_mod
    from mission.agents.swap import SwapDrone
    from mission.agents.swap_gcs import END_RANK_BASE
    g, now = _stub_gcs()
    g._end = {"formation_t": now, "t": now}
    g.home_pad = {"s3": (-362.0, 9.0), "s2": (-368.0, 15.0)}
    g.grant("home", ["s3"], now)
    g.grant("home", ["s2"], now + 30.0)
    g.grant("home", ["s3"], now + 31.0)                    # a re-send keeps its number
    assert [p["ranks"] for p in g.sent] == [{"s3": END_RANK_BASE}, {"s2": END_RANK_BASE + 1},
                                            {"s3": END_RANK_BASE}]
    assert all(p["phase"] == "formation" for p in g.sent)
    # the drone takes it over its old number and says it in its heartbeat
    d = object.__new__(SwapDrone)
    d.name, d.home_rank, d.extra, d.home_pad = "s2", 4, {"home_rank": 4}, None
    d.end_formation = True
    d.log = _Log()
    d.clock = lambda: now
    msg = SimpleNamespace(type="COMMAND", payload=g.sent[1])
    orig = swap_mod.SortieSurveyor.messages
    swap_mod.SortieSurveyor.messages = lambda self: [msg]
    try:
        d.messages()
    finally:
        swap_mod.SortieSurveyor.messages = orig
    assert d.home_rank == END_RANK_BASE + 1 and d.extra["home_rank"] == END_RANK_BASE + 1
    assert d.home_pad == (-368.0, 15.0)
    heard = {"s3": SimpleNamespace(extra={"home_rank": END_RANK_BASE}), "x9": SimpleNamespace(extra={})}
    d.table = SimpleNamespace(get=lambda n: heard.get(n))
    assert d.trickle_rank("s3") < d.trickle_rank("s2") < d.trickle_rank("x9")


def test_t9_154_a_lander_waiting_for_its_pad_claim_keeps_sending_its_hover_point():
    """b018 s7: over its pad at 74 m, drone 2 lost its pad claim to a take-off and waited 63 s inside
    claim_takeoff, which sent nothing: it slid 30 m west on its last target and left the geofence.
    With claim_hold set the point is sent on every tick of the wait; a drone on the ground still sends nothing."""
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    import threading

    def drone(rival_calls):
        d = object.__new__(SwapDrone)
        d.name, d.extra = "me", {}
        d.stop_event = threading.Event()
        d.sc = SimpleNamespace(takeoff_claim_s=0.3)
        d.log = _Log()
        d.t = 0.0
        d.clock = lambda: d.t
        d.poll = lambda: None
        d.sent, d.ticks = [], [0]
        d.send_checked = lambda x, y, z, velocity=None: d.sent.append((x, y, z, velocity))
        d._sleep_tick = lambda rate: setattr(d, "t", d.t + 1.0 / rate)
        d.wait_tick = lambda: (d.ticks.__setitem__(0, d.ticks[0] + 1), setattr(d, "t", d.t + 0.05))
        d.drone = SimpleNamespace(motion=SimpleNamespace(rate_hz=5.0))
        calls = [0]

        def rival(mine, pad):
            calls[0] += 1
            return "other" if calls[0] <= rival_calls else None
        d._takeoff_rival = rival
        return d

    d = drone(rival_calls=40)                                  # a rival for the first 40 looks
    d.claim_hold = (-356.0, 9.0, 74.0)
    assert d.claim_takeoff((-356.0, 9.0))
    assert len(d.sent) >= 40 and d.ticks[0] == 0
    assert set(d.sent) == {(-356.0, 9.0, 74.0, (0.0, 0.0, 0.0))}
    g = drone(rival_calls=40)                                  # on the ground: as before
    assert g.claim_takeoff()
    assert g.sent == [] and g.ticks[0] >= 40


def test_t9_164_end_plan_is_read_and_saved_schedules_keep_their_own():
    """T9-164 (b020: every run failed battery): the planner's end model includes D63's first wave
    and 60 s reserve; plans made before carry none and rebuild as they were made."""
    from mission.swap_plan import schedule_end_plan, end_plan_record, _with_end_plan
    from mission.swaps import SwapCfg
    from mission.settings import load_config, load_params
    cfg = load_config()
    params = load_params(cfg["params_file"])
    old = schedule_end_plan({})                              # plans made before T9-164
    assert old == {"wave_s": 0.0, "reserve_s": None, "relays_by_end": False, "home_by_end": False}
    new = end_plan_record(cfg)
    assert new["relays_by_end"] and new["home_by_end"] and new["reserve_s"] == 60 and new["wave_s"] > 0
    sc_old = SwapCfg(_with_end_plan(cfg, {}), params)
    assert sc_old.end_plan_wave_s == 0.0 and sc_old.end_plan_reserve_s is None
    assert not sc_old.end_plan_relays_by_end and not sc_old.end_plan_home_by_end
    sc_new = SwapCfg(_with_end_plan(cfg, {"end_plan": new}), params)
    assert sc_new.end_plan_relays_by_end and sc_new.end_plan_home_by_end and sc_new.end_plan_reserve_s == 60.0


def _end_planner(end_plan):
    from mission.mission_plan import _kit_grid, plan_mission
    from mission.swap_plan import SwapPlanner, _with_end_plan
    from mission.settings import load_config, load_params
    from mission.tools.t6a_dry_run import kit_manifest
    cfg = _with_end_plan(load_config(), {"end_plan": end_plan})
    params = load_params(cfg["params_file"])
    man = kit_manifest(24)
    plan = plan_mission(cfg, params, man)
    tl = plan.sorties["timeline"]
    takeoff = {n: t for n, t in tl["s1"]["takeoff_rel"].items()}
    roster = {"surveyor": {}, "relay": {}}
    for n, (k, i) in plan.roles.items():
        roster[k][i] = n
    spares = {v["name"]: ("surveyor", tuple(v["spawn"]["enu"][:2])) for v in man["vehicles"] if v["name"] not in plan.roles}
    end_t = cfg["mission"]["last_marker_s"] + tl["cycle_s"]
    return SwapPlanner(plan, cfg, params, roster, takeoff, spares, tl["s1"]["start_rel"], end_t, _kit_grid(man),
                       busy_until=max(takeoff.values()) + 30.0, failure_spares=[])


def test_t9_164_end_need_counts_the_first_wave_and_d63_reserve():
    """Every place's end need moves by (wave + D63 reserve - old reserve); relays (last in the
    trickle) keep the latest needs."""
    old = _end_planner({})
    new = _end_planner({"wave_s": 100.0, "reserve_s": 60.0})
    n_old, n_new = old.end_need(), new.end_need()
    assert set(n_old) == set(n_new)
    shift = 100.0 + 60.0 - old.sc.reserve_s
    for p in n_old:
        # (the trickle model from a later start: the same landing order and gaps, so the same shift
        # within a few seconds of the pass phase)
        assert abs(n_new[p] - n_old[p] - shift) < 60.0, (p, n_old[p], n_new[p])
    assert max(n_new, key=n_new.get)[0] == "relay"


def test_t9_164_no_relay_handover_after_the_mission_end():
    """D63 b: relays never swap after the end, so the planner refuses a relay handover after it."""
    sp = _end_planner({"relays_by_end": True})
    sp._t_off = dict(sp.takeoff)
    r = sp.try_job(("relay", 0), sp.end_t + 5.0, sp.roster["relay"][0], {}, {}, [], [], [], [], None, None)
    assert r == 1.0e6 and "D63" in sp._why
    sp2 = _end_planner({})
    sp2._t_off, sp2._seed = dict(sp2.takeoff), 0
    r2 = sp2.try_job(("relay", 0), sp2.end_t + 5.0, sp2.roster["relay"][0], {}, {}, [], [], [], [], None, None)
    assert r2 != 1.0e6                                       # (old plans: no such rule; here "no spare")


def test_t9_167_pad_use_counts_only_the_low_part():
    """T9-167: pad USE counts a take-off or landing only while the drone is airborne below
    R_SAFE + 1 m over its pad (D51, T9 Review 1 item 1); with column_ops the operations booked for
    the pairing rule are longer, and must not be what pad use measures."""
    sp = _end_planner({})
    sc = sp.sc
    a = 1000.0
    lo = sp.low_interval(a, a + 99.0, "x", "take-off")
    assert lo == (a, a + min(sc.low_z, sc.out_alt) / sc.climb)
    sp._note_low("tired", 1200.0, {"low_t": 1230.0, "land_t": 1240.0})
    assert sp.low_interval(1200.0, 1240.0, "tired", "landing") == (1230.0, 1240.0)
    assert sp.low_interval(1300.0, 1340.0, "other", "landing") == (1300.0, 1340.0)   # (unknown: as booked)


def test_t9_168_lane_spare_may_wait_back_from_the_exit():
    """T9-168 (as T9X-C16): a lane spare's plan may make it wait for its ride wait_back metres back
    from the corridor exit; 0 is the old flight exactly; a saved job without the field is 0."""
    from mission.swap_plan import Job
    sp = _end_planner({})
    sc = sp.sc
    if not sc.ride_slack_s:
        return                                                  # (no wait at the exit at all)
    n = next(iter(sp.spares0))
    pad = tuple(sp.spares0[n][1])
    tr0, i0 = sp.spare_surveyor_track(n, 8, pad, 900.0, 1150.0, sc.trail_m / sc.v, 0.0, 0.0, 0.0)
    tr3, i3 = sp.spare_surveyor_track(n, 8, pad, 900.0, 1150.0, sc.trail_m / sc.v, 0.0, 0.0, 30.0)
    assert i0["wait_back_m"] == 0.0 and i3["wait_back_m"] == 30.0
    g = sp.grid
    k = g.i(i0["ride_t"] - 1.0) - tr0.i0                       # (just before the ride starts: at the wait point)
    k3 = g.i(i3["ride_t"] - 1.0) - tr3.i0
    assert abs(tr0.xyz[k][0] - sc.exit_x) < 0.5
    assert abs(tr3.xyz[k3][0] - (sc.exit_x - 30.0)) < 0.5
    assert Job(num=1, kind="surveyor", pos=8, spare="a", tired="b", pad_from=(0, 0), launch_t=0,
               handover_t=1).wait_back_m == 0.0


def test_t9_183_a_drone_low_near_the_pads_goes_home_first():
    """b028 s5: spare 8 took off 4 s before the RECALL and waited at 47 m beside the pads for its
    wave turn (the far drones go first), while landers sent before it hovered at 74 m over pads
    18 m from it, waiting for it to clear: 2,000 s. The GCS now sends a drone heard low (below the
    home layer) within end_near_pad_m of a free wave pad first, nearest first."""
    from types import SimpleNamespace
    from mission.agents.swap_gcs import SwapGcs
    g = SwapGcs.__new__(SwapGcs)
    g.sc = SimpleNamespace(end_near_pad_m=40.0, back_alt=74.0)
    E = lambda x, y, z: SimpleNamespace(x=x, y=y, z=z)
    heard = {"8": E(-362.0, 15.0, 47.0), "6": E(-362.0, -3.0, 74.0), "far": E(-100.0, 0.0, 20.0),
             "9": E(-350.0, 0.0, 47.0)}
    g.table = SimpleNamespace(get=heard.get)
    pads = [(-362.0, 21.0), (-356.0, -9.0)]
    assert g._end_low_near_pads(["6", "far", "8", "9"], pads) == ["8", "9"]   # (high or far: not)
    assert g._end_low_near_pads(["6", "far"], pads) == []
    assert g._end_low_near_pads(["8"], []) == []
    from mission.settings import load_config
    assert load_config()["swaps"]["end_low_first"] is True


def test_t9_186_when_the_wave_pads_run_out_a_wave_drone_gets_a_free_pad_not_its_old_one():
    """b029 s5: the end had 2 wave pads; the third wave drone (0) kept its OLD pad (-356, -15), on
    which drone 20 (sent home there at its handover) had just landed - 0 hovered over it 2,000 s."""
    from types import SimpleNamespace
    from mission.agents.swap_gcs import SwapGcs
    g = SwapGcs.__new__(SwapGcs)
    g.plan = SimpleNamespace(spawn_pads={"a": (-356.0, -15.0), "b": (-356.0, -3.0), "c": (-362.0, 9.0),
                                         "d": (-368.0, 15.0)})
    g.pad_now = {"0": (-356.0, -15.0), "20": (-356.0, -15.0), "6": (-356.0, -3.0)}
    heard = {"0": SimpleNamespace(x=-300.0, y=10.0, z=74.0)}
    g.table = SimpleNamespace(get=heard.get)
    d = {"form_pads": {(0, "relay"): (-368.0, 15.0)}}
    assert g._end_fresh_pad("0", d) == (-362.0, 9.0)     # (not 20's, not 6's, not a formation pad)
    g.pad_now["x"] = (-362.0, 9.0)
    assert g._end_fresh_pad("0", d) is None              # (none left: the caller keeps the old one)
    from mission.settings import load_config
    assert load_config()["swaps"]["end_wave_pad_fresh"] is True


def test_t9_187_a_finishing_spare_out_of_radio_gives_up_by_itself_after_the_gcs_limit():
    """b029 s1/s2/s3/s12: the GCS gave a finish up after its time limit (300 s) and sent "back", which a
    spare out of its radio range never heard; it waited in place until the lab's end. Past the GCS's
    limit + finish_self_back_s with no HANDOVER, the spare takes it as "back" itself - not before."""
    import threading
    from types import SimpleNamespace
    from mission.agents.swap import SwapDrone
    s = SwapDrone.__new__(SwapDrone)
    t = {"now": 1906.0 + 300.0 + 30.0}
    s.clock = lambda: t["now"]
    s.stop_event = threading.Event()
    s.poll = lambda: None
    s.took_over = None
    s.rider = None
    s.drone = SimpleNamespace(motion=SimpleNamespace(rate_hz=10.0))
    s.sc = SimpleNamespace(end_finish_self_back_s=60.0, end_finish_timeout_s=300.0)
    s.stop_after, s.end_cmd, s._end_hold, s.name = 1906.0, {}, (100.0, 50.0), "sp"
    s.plan = SimpleNamespace(alt=20.0, out_alt=45.0)
    s.log = SimpleNamespace(event=lambda *a, **k: None)
    sent = []

    def tick(rate):
        t["now"] += 1.0
        if t["now"] > 1906.0 + 300.0 + 100.0:
            s.stop_event.set()
    s.send_checked = lambda *a, **k: sent.append(t["now"])
    s._sleep_tick = tick
    s._end_finish_undone = lambda job, z: ("back", t["now"])
    r = SwapDrone._surveyor_wait_takeover(s, {"num": 26})
    assert r[0] == "back" and r[1] > 1906.0 + 360.0      # (only after 300 + 60 s)
    assert sent and min(sent) < 1906.0 + 360.0           # (it held its place until then)
    from mission.settings import load_config
    assert float(load_config()["swaps"]["end"]["finish_self_back_s"]) == 60.0


def test_t9_191_the_gcs_never_hands_out_a_pad_it_hears_a_drone_sitting_on():
    """b030 s4: the end's wave pads included (-368, -9) while drone 18 sat on it; drone 6 was sent there
    and hovered over it for 2,100 s. Whatever the bookkeeping (pad_now) says, a pad a drone is heard
    sitting on (below 1 m, within 3 m) is not handed out; a drone in the air over it does not count."""
    from types import SimpleNamespace
    from mission.agents.swap_gcs import SwapGcs
    from mission.settings import load_config
    g = SwapGcs.__new__(SwapGcs)
    g.sc = SimpleNamespace(pads_heard_occupied=True)
    g.plan = SimpleNamespace(spawn_pads={"a": (-368.0, -9.0), "b": (-362.0, 9.0), "c": (-356.0, 15.0)})
    g.pad_now = {"18": (-374.0, 3.0)}                          # (the bookkeeping is wrong about 18)
    g.drones = ["18", "6", "9"]
    heard = {"18": SimpleNamespace(x=-368.1, y=-9.2, z=0.19), "6": SimpleNamespace(x=-300.0, y=0.0, z=74.0),
             "9": SimpleNamespace(x=-362.0, y=9.0, z=20.0)}
    g.table = SimpleNamespace(get=heard.get)
    assert SwapGcs._pads_heard_occupied(g) == {(-368.0, -9.0)}
    d = {"form_pads": {}}
    assert g._end_fresh_pad("6", d) in {(-362.0, 9.0), (-356.0, 15.0)}
    g.sc.pads_heard_occupied = False
    assert SwapGcs._pads_heard_occupied(g) == set()
    assert load_config()["swaps"]["pads_heard_occupied"] is True
