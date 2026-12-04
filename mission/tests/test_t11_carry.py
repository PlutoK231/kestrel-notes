"""T10 Review 3, carried into T11 (Dev 2's items): workers never hold (1a); the drone re-arms
before take-off when the autopilot disarmed itself on the pad (3a); the take-off lead is the
measured 1.8 s (3b)."""
from types import SimpleNamespace

import numpy as np

from mission.agents.follower import CpaBrake, Follower, Pilot


def _track(z, v=9.0, seq=1, t0=0.0):
    pts = np.array([[v * 0.5 * k, 0.0, z] for k in range(13)])
    return dict(seq=seq, t_start=t0, dt=0.5, points=pts, arm=False, land_k=None)


def test_a_worker_far_behind_its_place_keeps_following_it():
    f = Follower("d", on_ground=False)
    f.on_track(_track(30.0))                                         # on the work layer (30 m)
    p = Pilot(f, CpaBrake(20.0), hold_m=8.0, resume_m=4.0, work_alt=30.0)
    a = p.step(2.0, (18.0 - 20.0, 0, 30), (0, 0, 0), [])              # 20 m behind its place
    assert a[0] == "fly" and not p.holding and p.holds == 0


def test_a_drone_in_transit_still_holds_and_flies_again_on_the_work_layer():
    f = Follower("d", on_ground=False)
    f.on_track(_track(54.0))                                         # OUT layer: in transit
    p = Pilot(f, CpaBrake(20.0), hold_m=8.0, resume_m=4.0, work_alt=30.0)
    assert p.step(2.0, (18.0 - 9.0, 0, 54), (0, 0, 0), [])[0] == "hold" and p.holding
    f.on_track(_track(30.0, seq=2, t0=2.0))                          # its new TRACK: down to its place
    assert p.step(2.5, (9.0, 0, 50), (0, 0, 0), [])[0] == "fly" and not p.holding
    # work_alt None = T10 Review 2's rule (anyone holds): the old tests keep it
    f2 = Follower("e", on_ground=False)
    f2.on_track(_track(30.0))
    assert Pilot(f2, CpaBrake(20.0)).step(2.0, (-2.0, 0, 30), (0, 0, 0), [])[0] == "hold"


class _Drone:
    def __init__(self, armed):
        self.armed, self.calls = armed, []

    def telemetry(self):
        return SimpleNamespace(armed=self.armed)

    def set_guided(self):
        self.calls.append("guided")

    def arm(self):
        self.calls.append("arm")
        self.armed = True

    def takeoff(self, alt):
        self.calls.append("takeoff")

    def point_camera_down(self):
        pass


def _ground_drone(armed, lead_rearmed=1.8):
    from mission.agents.follower import ConductorDrone
    f = Follower("d", on_ground=True)
    pts = np.array([[0.0, 0.0, 0.0]] * 4 + [[0.0, 0.0, 1.0 * k] for k in range(1, 10)])   # leaves the pad at 2 s
    f.on_track(dict(seq=1, t_start=0.0, dt=0.5, points=pts, arm=True, land_k=None))
    events = []
    me = SimpleNamespace(drone=_Drone(armed), follower=f, extra={"ready": True, "landed": False},
                         takeoff_lead_s=1.8, rearm_before_s=2.0, _rearm_checked=False, takeoff_alt=2.0,
                         takeoff_lead_rearmed_s=lead_rearmed, _rearmed=False,
                         step=lambda r: r, log=SimpleNamespace(event=lambda *a, **k: events.append(a)),
                         set_state=lambda s: None, name="d")
    return ConductorDrone, me, events


def test_rearm_before_takeoff_when_the_autopilot_disarmed_itself():
    CD, me, events = _ground_drone(armed=False)
    CD._ground(me, -2.5)                       # more than 1.8 + 2 s before lift-off: not yet
    assert me.drone.calls == []
    CD._ground(me, -1.7)                       # within rearm_before_s of the take-off command
    assert me.drone.calls == ["guided", "arm"]
    CD._ground(me, 0.3)                        # take-off command 1.8 s before the TRACK leaves
    assert me.drone.calls[-1] == "takeoff" and not me.follower.on_ground
    # still armed: no second arm
    CD2, me2, _ = _ground_drone(armed=True)
    for t in (-1.7, 0.3):
        CD2._ground(me2, t)
    assert me2.drone.calls == ["takeoff"]


def test_a_rearmed_drone_gets_the_longer_takeoff_lead():
    """T12 Review 3: a drone that had to arm again leaves the pad 3.6-3.8 s after the take-off
    command (Dev 3, real autopilot): its command goes out takeoff_lead_rearmed_s ahead, and the
    armed check comes early enough for that."""
    CD, me, _ = _ground_drone(armed=False, lead_rearmed=3.7)
    CD._ground(me, -4.0)                       # 3.7 + 2 s before the TRACK leaves the pad (at 2 s): not yet
    assert me.drone.calls == []
    CD._ground(me, -3.6)                       # the check: disarmed -> armed again
    assert me.drone.calls == ["guided", "arm"]
    CD._ground(me, -2.4)                       # the TRACK is still on the pad 3.7 s from now: not yet
    assert me.drone.calls == ["guided", "arm"]
    CD._ground(me, -1.6)                       # 3.6 s before: the take-off command goes out
    assert me.drone.calls[-1] == "takeoff"
    CD2, me2, _ = _ground_drone(armed=True, lead_rearmed=3.7)      # never disarmed: the 1.8 s lead
    for t in (-3.6, -1.6, -0.5):
        CD2._ground(me2, t)
    assert me2.drone.calls == []
    CD2._ground(me2, 0.3)
    assert me2.drone.calls == ["takeoff"]
    from mission.settings import load_config
    assert load_config()["conductor"]["takeoff_lead_rearmed_s"] == 3.7


def test_takeoff_lead_is_the_measured_one():
    from mission.settings import load_config
    from mission.tools.t6a_dry_run import MANIFEST_1KM
    assert load_config(manifest=MANIFEST_1KM)["conductor"]["takeoff_lead_s"] == 1.8


def test_checker_names_the_state_and_the_drone_behind_a_radio_cut():
    """T10 Review 3 item 2: a cut second split by the cut drone's state and by the drone whose
    absence cut it (the one that, put back on its committed track, joins it again)."""
    from analysis.t10_check import radio_cut_causes
    from mission.conductor.checks import radio_miss
    from mission.tools.t10_dry_run import PH
    names = ["d_r0", "d_s0"]
    T = 5
    plan = {"d_r0": np.tile([80.0, 0, 20], (T, 1)), "d_s0": np.tile([160.0, 0, 20], (T, 1))}
    H = np.stack([plan["d_r0"], plan["d_s0"]], axis=1)              # (T, N, 3)
    H[2:, 0] = [300.0, 0, 20]                                        # the relay drifts off from t = 2
    c = SimpleNamespace(R=plan, i=lambda t: int(round(t)), geo=SimpleNamespace(gcs=(0.0, 0.0, 2.0)))
    phase = np.full((T, 2), PH["place"])
    phase[:, 0] = PH["home"]
    act = np.ones((T, 2), int)
    r = dict(names=names, t0=0.0, dt=1.0, phase=phase, act=act)
    P, A = H.transpose(1, 0, 2), np.ones((2, T), bool)
    miss = radio_miss(P, A, c.geo.gcs, 95.0)
    out = radio_cut_causes(c, r, P, A, miss, 1, 95.0)
    assert out["by_state"] == {"going home": 3, "worker": 3}
    assert out["by_culprit"] == {"r0": 3} and out["by_culprit_state"] == {"going home": 3}


def test_conductor_begins_when_start_is_decided_and_again_when_start_is_postponed():
    """T10 Review 3 item 3c: the GCS builds the conductor when START is decided, start_lead_s
    before START; until START its TRACKs keep every worker on its place, and they leave it at
    START. A postponed START builds it again, and the sequence numbers carry on (a drone keeps
    only the newest TRACK)."""
    from mission.agents.base import NeighbourTable
    from mission.agents.swap_gcs import ConductorHook, SwapGcs
    from mission.settings import load_config, load_params
    from mission.tools.t6a_dry_run import kit_manifest

    class Gcs:
        name = "gcs"
        log = SimpleNamespace(event=lambda *a, **k: None)

        def __init__(self):
            self.table, self.tracks = NeighbourTable(2.0), []

        def send_track(self, n, msg, now):
            self.tracks.append((now, n, msg))

    cfg = load_config()
    gcs = Gcs()
    g = SimpleNamespace(cond=ConductorHook(gcs, cfg, load_params(cfg["params_file"]), kit_manifest(24)),
                        t0s={1: 449.0}, real_takeoff={})
    SwapGcs.conductor_begin(g, 441.0)                       # START decided at 441 for 449
    c = g.cond.conductor
    assert c is not None and c.t_start == 449.0
    for now in (441.0, 442.0, 443.0):
        g.cond.cycle(now)
    first = [m for now, n, m in gcs.tracks if now == 441.0]
    assert first and all(m["t_start"] < 449.0 for m in first)          # TRACKs before START
    worker = next(n for n in c.names if c.state[n] == "work")
    pts = [m for now, n, m in gcs.tracks if n == worker][-1]["points"]
    assert np.allclose(pts[0], pts[-1])                                # ... that say "stay on your place"
    assert not np.allclose(c.R[worker][c.i(449.0)], c.R[worker][c.i(459.0)])   # and it leaves at START
    SwapGcs.conductor_begin(g, 443.5)                       # same START: nothing is built again
    assert g.cond.conductor is c
    seq = dict(c.seq)
    g.t0s[1] = 457.0                                        # START postponed
    SwapGcs.conductor_begin(g, 444.0)
    c2 = g.cond.conductor
    assert c2 is not c and c2.t_start == 457.0
    assert all(c2.seq[n] >= seq[n] for n in c2.names)
    g.cond.cycle(445.0)
    assert [m for now, n, m in gcs.tracks if now == 445.0 and n == worker][0]["seq"] > seq[worker]


def test_a_drone_that_disarms_after_the_check_arms_again_before_its_take_off():
    """T12-50, seen in inf_smoke2 (drone 26, sim 562 s): ARMed 12.5 s before its lift, the
    autopilot disarmed itself after the one armed-check; the take-off went out disarmed and the
    agent failed. Now the check runs every step, and a take-off is never sent disarmed."""
    CD, me, events = _ground_drone(armed=True)
    CD._ground(me, -1.7)                       # the check: still armed, nothing to do
    assert me.drone.calls == []
    me.drone.armed = False                     # the autopilot's own disarm on the pad
    CD._ground(me, -0.5)                       # still before the take-off command: armed again
    assert me.drone.calls == ["guided", "arm"]
    CD2, me2, _ = _ground_drone(armed=True)
    CD2._ground(me2, -1.7)
    me2.drone.armed = False
    me2.drone.takeoff = lambda alt: (_ for _ in ()).throw(AssertionError("take-off sent disarmed"))
    me2.drone.arm = lambda: setattr(me2.drone, "armed", False)    # arming does not take yet
    CD2._ground(me2, 0.3)                      # the moment of take-off, disarmed: no take-off
    assert me2.follower.on_ground
    me2.drone.arm = lambda: setattr(me2.drone, "armed", True)
    me2.drone.takeoff = lambda alt: me2.drone.calls.append("takeoff")
    CD2._ground(me2, 0.5)                      # armed again: it takes off now (the lift pause
    CD2._ground(me2, 0.6)                      # and the missed-lift rule cover the delay)
    assert me2.drone.calls[-1] == "takeoff" and not me2.follower.on_ground


def test_no_take_off_goes_out_while_the_autopilots_disarm_timer_may_fire_and_a_failed_one_is_a_missed_lift():
    """T12-62, seen in inf_pkg2_s2 (package 2, drone 4k_19, sim 560 s): armed at 550.07, take-off command
    at 560.07, the autopilot's 10 s disarm in the same instant; the take-off was resent for 90 s to a
    disarmed drone and the agent's failure ended the mission."""
    CD, me, events = _ground_drone(armed=True)
    me.disarm_guard_s, me._armed_at, me._takeoff_waits = (8.5, 11.5), -9.7, False     # armed 10 s before the command
    CD._ground(me, 0.3)                        # the take-off moment, armed for 10.0 s: nothing is sent
    assert me.drone.calls == [] and me.follower.on_ground
    me.drone.armed = False                     # the autopilot's timer fired
    CD._ground(me, 0.4)                        # armed again, and (freshly armed) it takes off at once
    assert me.drone.calls == ["guided", "arm", "takeoff"] and me._armed_at == 0.4 and not me.follower.on_ground
    # armed only 4 s before (the usual case): no waiting
    CD2, me2, _ = _ground_drone(armed=True)
    me2.disarm_guard_s, me2._armed_at, me2._takeoff_waits = (8.5, 11.5), -3.7, False
    CD2._ground(me2, 0.3)
    assert me2.drone.calls == ["takeoff"]
    # a take-off the flight library reports as failed: the drone stays on its pad and says so
    CD3, me3, ev3 = _ground_drone(armed=True)
    me3.disarm_guard_s, me3._armed_at, me3._takeoff_waits = (8.5, 11.5), -3.7, False

    class Failed:
        reason = "take off to 2 m: not done after 90 sim s"

        def __bool__(self):
            return False
    me3.drone.takeoff = lambda alt: Failed()
    CD3._ground(me3, 0.3)                      # (before: RuntimeError, the agent failed, the mission ended)
    assert me3.follower.on_ground and me3.extra["lift_missed"] and not me3.extra["ready"]
    assert any(e[1] == "t10_takeoff_failed" for e in ev3)
    from mission.settings import load_config
    assert load_config()["conductor"]["disarm_guard_s"] == [8.5, 11.5]
