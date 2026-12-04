"""
follower.py - what a drone does in T10's conductor mode (design T10_CONDUCTOR.md sections 3 R7
and 5; task T10 part B item 2).

The drone decides nothing about where to go. The conductor at the GCS sends it, once per sim
second, a TRACK: the next 6 s of its committed track (13 points, 0.5 s apart; see
mission/messages.py). The follower:

  * keeps the NEWEST TRACK by sequence number (a late or repeated one is ignored; because of
    the conductor's commit rule an old one would still be right, only shorter);
  * 10 times a second interpolates position, velocity (difference) and acceleration (second
    difference) at the drone's own sim time (its boot clock, CLAUDE.md rule 11) and returns them
    as ONE target (position + velocity + acceleration feed-forward) for the speed governor;
  * when the TRACK runs out (6 s without a new one) holds the last point (brake, hover);
  * LAND flag: from that point's time, LAND mode at that point;
  * ARM flag: on the ground, arm and switch to GUIDED (mode "arm"); the drone reports ready
    in its heartbeat; it lifts off only when its TRACK first leaves the ground;
  * after a LAND the drone stays on the ground until a new ARM. (The prototype found that a
    drone whose LAND ended early still holds track points above its pad for a few seconds; a
    follower that took those for a lift-off took off again: T10-P-5.)

The only rule the drone keeps for itself is the CPA brake (CpaBrake below): it should never
fire, and every firing is logged as a conductor bug.

Interfaces (docs/results/T10.md): Follower.on_track(msg) and Follower.step(t) ->
(pos, vel, acc, mode). mode is one of:
    "idle"   on the ground, nothing to do (pos is None)
    "arm"    on the ground: arm and GUIDED, wait (pos is None)
    "fly"    fly the target (pos, vel, acc)
    "hold"   the TRACK ran out: hold pos (vel and acc are zero)
    "land"   LAND mode at pos
"""
import math

import numpy as np

AIRBORNE_Z = 0.5          # a track point above this is in the air (the conductor's own rule)


class Follower:
    def __init__(self, name, on_ground=True):
        self.name = name
        self.track = None             # the newest TRACK held (dict, see messages.decode_track)
        self.seq = -1
        self.on_ground = on_ground    # True while landed (or before the first lift-off)
        self.armed = False
        self.landing = False
        self.received = 0
        self.ignored = 0
        self.slow_tail = False        # T12-44: slow down together over the last 2 s of an unrenewed TRACK (conductor.slow_tail)

    # ------------------------------------------------------------------ the radio side
    def on_track(self, msg):
        """A TRACK arrived. Keep it only if it is newer than the one held."""
        self.received += 1
        if msg["seq"] <= self.seq:
            self.ignored += 1
            return False
        self.track, self.seq = msg, int(msg["seq"])
        if msg.get("arm") and self.on_ground:
            self.armed = True
        if msg.get("disarm") and self.on_ground:
            self.armed = False
        return True

    # ------------------------------------------------------------------ the 10 Hz step
    def sample(self, t):
        """Position, velocity and acceleration of the held TRACK at sim time t, and whether t is
        past its last point. None if no TRACK is held."""
        tr = self.track
        if tr is None:
            return None
        P = np.asarray(tr["points"], float)
        K, dt = len(P), float(tr["dt"])
        f = (t - float(tr["t_start"])) / dt
        if f >= K - 1:
            return P[-1].copy(), np.zeros(3), np.zeros(3), True
        f = max(f, 0.0)
        k = int(math.floor(f))
        w = f - k
        p0, p1 = P[k], P[k + 1]
        pos = p0 * (1.0 - w) + p1 * w
        vel = (p1 - p0) / dt
        acc = (P[k + 2] - 2.0 * p1 + p0) / (dt * dt) if k + 2 < K else np.zeros(3)
        return pos, vel, acc, False

    def play_time(self, t):
        """T12-44 (conductor/clock.py): a TRACK that is not renewed is played ever slower over its last
        2 s, so all drones come to rest together at its end. Returns (time to play, rate 0..1)."""
        from mission.conductor.clock import played
        tr = self.track
        span = 0.0 if tr is None else (len(tr["points"]) - 1) * float(tr["dt"])
        if not self.slow_tail or tr is None or span < 5.9:
            return t, 1.0
        t0 = float(tr["t_start"])
        p, rate = played(t - t0, span)                 # (T12-57: over the last 2 s of what it holds)
        return (t, 1.0) if rate >= 1.0 else (t0 + p, rate)

    def land_point(self, t):
        """The LAND point if the held TRACK says LAND at or before t, else None."""
        tr = self.track
        if tr is None or tr.get("land_k") is None:
            return None
        k = int(tr["land_k"])
        if t >= float(tr["t_start"]) + k * float(tr["dt"]) - 1e-9:
            return np.asarray(tr["points"], float)[k].copy()
        return None

    def step(self, t):
        """(pos, vel, acc, mode) for sim time t (see the module docstring)."""
        if self.landing:
            return self._land_pos, np.zeros(3), np.zeros(3), "land"
        s = self.sample(t)
        if self.on_ground:
            if s is None or not self.armed:
                return None, None, None, "idle"
            pos, vel, acc, _past = s
            if pos[2] <= AIRBORNE_Z:
                return None, None, None, "arm"
            self.on_ground = False                 # the track has left the ground: lift-off
        if s is None:
            return None, None, None, "hold"
        t, rate = self.play_time(t)
        if rate < 1.0:
            s = self.sample(t)
            s = (s[0], s[1] * rate, s[2] * rate, s[3] or rate <= 0.0)
        lp = self.land_point(t)
        if lp is not None:
            self.landing = True
            self._land_pos = lp
            return lp, np.zeros(3), np.zeros(3), "land"
        pos, vel, acc, past = s
        if past:
            return pos, np.zeros(3), np.zeros(3), "hold"
        return pos, vel, acc, "fly"

    def landed(self):
        """Touchdown after LAND (the autopilot disarmed): back on the ground, waits for a new ARM."""
        self.on_ground = True
        self.landing = False
        self.armed = False

    def tracking_error(self, t, own_pos):
        """Distance (m) between where the drone is and where its TRACK says it should be now
        (0 on the ground or with no TRACK). Goes into the heartbeat (messages.heartbeat_extra)."""
        if self.on_ground:
            return 0.0
        s = self.sample(self.play_time(t)[0])
        if s is None:
            return 0.0
        return float(np.linalg.norm(np.asarray(own_pos, float) - s[0]))


class CpaBrake:
    """The drone's last guard (design R7): brake to a hover if a heard drone is predicted to come
    closer than R_SAFE within the next horizon_s. It should never fire; every firing is a bug in
    the conductor and is logged as such by the caller.

    T10 Review 2 item 1b (owner's idea): the prediction follows the PLANNED paths, not straight
    lines. Committed tracks curve (rides, slides, turns), and straight-line extrapolation put two
    drones the conductor kept 24 m apart under 20 m (Review 2: 247 firings in one mission).
      * each heard drone along the next 3 s of its own TRACK, which its heartbeat carries
        (`path`: points at +1, +2, +3 s after the heartbeat's time, see messages.encode_path);
      * this drone along its own TRACK (`own_path(t)` -> position, or None);
      * straight lines (heard position + velocity) for a drone that is off its path (its heard
        track_err_m > path_err_m), has no path, or was not heard for more than stale_s; heard
        more than max_age_s ago it is ignored (the conductor already treats it as a keep-out tube);
      * this drone in a straight line too when it is itself off its track (own_err > path_err_m).
    The closest approach is sampled every step_s over [0, horizon_s].

    T12-43 (the 3.6 m pair of the threaded run at 1.5x, and the 15.7 m pair at 0.5x: in both the plan
    kept its distance and the BRAKE made the breach, by stopping a drone in front of one behind it):
      * a heard path is used only as far as it reaches (t_heard + 3 s), never extrapolated: an old
        heartbeat makes the look-ahead shorter, not wrong;
      * the drone brakes ONLY IF THAT HELPS: the closest approach when it stops at brake_mps2 must be
        larger (by gain_m) than when it flies on. Ahead of a faster drone, stopping is the wrong way
        out; that other drone's own brake, for which stopping does help, is the right one."""

    def __init__(self, r_safe, horizon_s=3.0, stale_s=1.0, path_err_m=3.0, max_age_s=3.0, step_s=0.1,
                 brake_mps2=4.0, gain_m=0.5):
        self.brake_a, self.gain = float(brake_mps2), float(gain_m)
        self.withheld = 0               # threats where braking would not have helped (counted)
        self.r_safe = float(r_safe)
        self.horizon = float(horizon_s)
        self.stale = float(stale_s)
        self.path_err = float(path_err_m)
        self.max_age = float(max_age_s)
        self.step = float(step_s)
        self.fired = 0
        self.straight = 0               # predictions that fell back to a straight line (counted)
        self._tau = np.arange(0.0, self.horizon + 1e-9, self.step)

    @staticmethod
    def _along(t0, p0, path, times):
        """Positions at `times` along p0 (at t0) then path[k] at t0 + k + 1 (linear between,
        the last segment's velocity beyond the end)."""
        T = np.array([t0] + [t0 + k + 1.0 for k in range(len(path))])
        P = np.vstack([np.asarray(p0, float)] + [np.asarray(q, float) for q in path])
        out = np.empty((len(times), 3))
        for d in range(3):
            out[:, d] = np.interp(times, T, P[:, d])
        late = times > T[-1]
        if late.any() and len(T) > 1:
            v = (P[-1] - P[-2]) / (T[-1] - T[-2])
            out[late] = P[-1] + np.outer(times[late] - T[-1], v)
        return out

    def check(self, t, own_pos, own_vel, heard, own_path=None, own_err=0.0):
        """heard: iterable of (name, t_heard, pos, vel[, path[, track_err_m]]). own_path: a function
        t -> planned position of this drone (or None). Returns (name, d_min, t_cpa) of the first
        threat, or None. Only drones in the air (z > 0.5 m) on both sides."""
        p0 = np.asarray(own_pos, float)
        v0 = np.asarray(own_vel, float)
        if p0[2] <= AIRBORNE_Z:
            return None
        times = t + self._tau
        mine = None
        if own_path is not None and own_err <= self.path_err:
            planned = [own_path(x) for x in times]
            if all(q is not None for q in planned):
                # where we are now, then shifted by our plan's motion (keeps our real offset)
                P = np.asarray(planned, float)
                mine = p0 + (P - P[0])
        if mine is None:
            mine = p0 + np.outer(self._tau, v0)
        sp = float(np.linalg.norm(v0))                  # where a stop from here would leave us (T12-43)
        ta = np.minimum(self._tau, sp / self.brake_a if sp > 1e-6 else 0.0)
        stop = p0 + (np.outer(sp * ta - 0.5 * self.brake_a * ta ** 2, v0 / sp) if sp > 1e-6 else 0.0 * np.outer(ta, v0))
        for h in heard:
            name, t_h, pos, vel = h[0], h[1], h[2], h[3]
            path = h[4] if len(h) > 4 else None
            err = h[5] if len(h) > 5 and h[5] is not None else 0.0
            age = t - t_h
            if age > self.max_age:
                continue
            q = np.asarray(pos, float)
            u = np.asarray(vel, float) if vel is not None else np.zeros(3)
            # far apart: no closing speed of two drones (<= 2 x 12.5 m/s) brings them within r_safe
            if float(np.linalg.norm(q - p0)) > self.r_safe + (self.horizon + age) * 25.0:
                continue
            if q[2] <= AIRBORNE_Z and not path:
                continue                        # on its pad (a lift-off is announced by its path)
            if path and age <= self.stale and err <= self.path_err:
                theirs = self._along(t_h, q, path, times)
                reach = times <= t_h + len(path) + 1e-9
            else:
                reach = np.ones(len(times), bool)
                self.straight += 1
                theirs = q + np.outer(times - t_h, u)
            if theirs[0, 2] <= AIRBORNE_Z:
                continue
            d = np.linalg.norm(theirs - mine, axis=1)
            d = np.where((theirs[:, 2] > AIRBORNE_Z) & reach, d, np.inf)
            k = int(np.argmin(d))
            if d[k] < self.r_safe:
                ds = np.where((theirs[:, 2] > AIRBORNE_Z) & reach, np.linalg.norm(theirs - stop, axis=1), np.inf)
                if float(ds.min()) < float(d[k]) + self.gain and d[0] > 0.0 and sp > 0.3:
                    self.withheld += 1
                    continue                    # (stopping would not keep us further away: fly on, T12-43)
                self.fired += 1
                self.last = dict(other=name, d_min=float(d[k]), t_cpa=float(self._tau[k]), own_err=float(own_err),
                                 their_err=float(err), along_path=bool(path and age <= self.stale and err <= self.path_err))
                return name, float(d[k]), float(self._tau[k])
        return None


class Pilot:
    """The decision of one follower tick, shared by the mission agent (ConductorDrone) and the
    dry-run harness (mission/tools/t10_dry_run.py) so both fly exactly the same rules:

      "fly"   pos / vel / acc of the TRACK -> the speed governor's send()
      "hold"  the TRACK ran out, or (Review 2 item 1c, NO CHASING) the drone is more than
              hold_m off its TRACK horizontally: stop where it is (the governor's brake) and say
              so in the heartbeat (`holding`); the conductor's lateness rule re-times its future
              from where it is. It flies again when its TRACK is back within resume_m of it.
              T10-P-12: only the HORIZONTAL error starts a hold. A vertical lag (a lift-off 2 s
              late, a climb that starts faster than the 2.5 m/s^2 ramp) is never a chase: the
              governor's vertical cap (5 m/s) is the tracks' own climb rate, so the drone follows
              at the track's speed, the lag shrinks only where the track levels off, and holding
              would leave it stopped half-way up its climb (dry runs: 21 % of climb time; the
              agent test: stuck at 11 m). The full 3D error is still reported (track_err_m).
      "brake" the CPA brake fired (a conductor bug: logged and counted)
      "land" / "arm" / "idle" as Follower.step

    T10 Review 3 item 1a (carried into T11): WORKERS NEVER HOLD. The hold is for drones in
    transit (spares going out, tired drones going home, on the OUT / HOME layers). A drone whose
    TRACK point is on the work layer (within worker_band_m of work_alt: a surveyor or relay on
    its place, a spare beside it or sliding in) keeps following its TRACK through the governor
    (<= 10 m/s); its last guard is the CPA brake along the paths. The line stops at every turn,
    so a worker that fell behind catches up there. A drone that was holding and whose TRACK comes
    down to the work layer flies again. work_alt None = everyone may hold (T10's rule).

    path_for_heartbeat(t): the next 3 s of this drone's own TRACK (points at t + 1, 2, 3 s) for
    its heartbeat (Review 2 item 1b), or None when it has none to give (on the ground, holding,
    landing)."""

    def __init__(self, follower, cpa, hold_m=8.0, resume_m=4.0, work_alt=None, worker_band_m=6.0):
        self.f, self.cpa = follower, cpa
        self.hold_m, self.resume_m = float(hold_m), float(resume_m)
        self.work_alt = None if work_alt is None else float(work_alt)
        self.worker_band_m = float(worker_band_m)
        self.land_begun, self.land_over_m = False, 2.0      # (T12-45)
        self.holding = False
        self.holds = 0                  # times it started holding (counted)
        self.braking = False

    def step(self, t, own_pos, own_vel, heard):
        f = self.f
        pos, vel, acc, mode = f.step(t)
        if mode == "land" and not self.land_begun:
            # T12-45: LAND only over the pad. A late drone landed where it happened to be (9 m off its
            # pad, and the next one 4 m beside it): first over the pad at its own height, then down to
            # the LAND height, then LAND.
            own = np.asarray(own_pos, float)
            if float(np.hypot(*(own[:2] - pos[:2]))) > self.land_over_m:
                self.holding = self.braking = False
                return "fly", np.array([pos[0], pos[1], max(float(own[2]), float(pos[2]))]), np.zeros(3), np.zeros(3), 0.0
            if own[2] > float(pos[2]) + 3.0:
                self.holding = self.braking = False
                return "fly", np.asarray(pos, float), np.zeros(3), np.zeros(3), 0.0
            self.land_begun = True
        if mode != "land":
            self.land_begun = False
        if mode in ("idle", "arm", "land"):
            self.holding = self.braking = False
            return mode, pos, vel, acc, None
        if pos is None or mode == "hold":
            return "hold", pos, None, None, None
        d = np.asarray(own_pos, float) - pos
        err = float(np.linalg.norm(d))
        err_h = float(np.hypot(d[0], d[1]))
        worker = self.work_alt is not None and (abs(float(pos[2]) - self.work_alt) <= self.worker_band_m
                                                or bool((f.track or {}).get("work")))     # (T12-10: the TRACK's own flag)
        if self.holding and (err_h <= self.resume_m or worker):
            self.holding = False
        elif not self.holding and err_h > self.hold_m and not worker:
            self.holding = True
            self.holds += 1
        if self.holding:
            return "hold", None, None, None, err
        def own_path(x):
            smp = f.sample(x)
            return None if smp is None else smp[0]
        threat = self.cpa.check(t, own_pos, own_vel, heard, own_path=own_path, own_err=err)
        if threat is not None:
            self.braking = True
            return "brake", None, None, None, threat
        self.braking = False
        return "fly", pos, vel, acc, err

    def path_for_heartbeat(self, t):
        f = self.f
        if f.on_ground or f.landing or self.holding or f.track is None:
            return None
        out = []
        for k in (1.0, 2.0, 3.0):
            s = f.sample(t + k)
            if s is None:
                return None
            out.append([round(float(c), 1) for c in s[0]])
        return out


# ---------------------------------------------------------------------------------------------
# The drone agent of mission.mode: conductor (task T10 part B items 2-4).
# ---------------------------------------------------------------------------------------------
import threading
import time

from mission.agents.swap import SwapDrone
from mission.messages import as_sent, decode_track
from mission.radio import GCS


class ConductorDrone(SwapDrone):
    """Every drone of the conductor mission.

    Before START a formation drone flies T7r2's launch exactly as before (launch grant, take-off,
    fly out to its place: SwapDrone's code, unchanged; Dev 1's conductor starts with the
    formation on its places). It then hovers there until its first TRACK. From then on, and for
    every spare from the pad, it flies ONLY what its TRACKs say (Follower) through the existing
    speed governor (10 m/s cap, fence clamp); its one own rule is the CPA brake.

    None of T9's run-time swap rules runs (task T10 part B item 4): run() is our own and never
    reaches SwapDrone's work / fly_job / handover / go-home code or MissionDrone's rule methods
    (safety hold `guard`, `send_checked`, the yields, give-way, the landing queue, fly_leg /
    fly_path / vertical with their holds). mission/tests/test_t10_follower.py proves it by making
    every one of them raise while a drone arms, lifts off, flies, lands and is sent again.

    It keeps SwapDrone's camera and POI reports (any drone may sweep a lane)."""

    # every T9 / T6 run-time rule a drone used to apply for itself (the test patches these)
    RULES = ("guard", "send_checked", "conflict", "mutual_hold_yield", "yield_climb_rate", "yield_keep_start",
             "yield_keep", "descent_yield_rate", "check_give_way", "give_way", "give_way_side_step",
             "queue_target", "move_up_queue", "step_toward_silent_lead", "point_zero_blocker", "climb_yield_rate",
             "fly_leg", "fly_path", "vertical", "go_home", "trickle_home", "land", "lab_stall")

    def __init__(self, name, stack, plan, cfg, log, drone, params):
        SwapDrone.__init__(self, name, stack, plan, cfg, log, drone, params)
        c = cfg.get("conductor", {})
        self.rate_hz = float(c.get("follower_hz", 10.0))
        # D60 a / T9-112: the simulator's drone leaves the pad ~5.1 s (median; p90 5.5) after the
        # take-off command, so the command goes out that long before the TRACK leaves the ground
        self.takeoff_lead_s = float(c.get("takeoff_lead_s", 5.1))
        # T10 Review 3 item 3a: the real autopilot disarms itself 10 s after arming on the pad, and
        # a lift is often granted later than planned: check (and re-arm) this long before take-off
        self.rearm_before_s = float(c.get("rearm_before_s", 2.0))
        self._rearm_checked = False
        # T12 Review 3: a drone that had to arm AGAIN leaves the pad 3.6-3.8 s after the take-off command
        # (Dev 3's measurement), not 1.8 s: the lead for the drone's actual state
        self.takeoff_lead_rearmed_s = float(c.get("takeoff_lead_rearmed_s", self.takeoff_lead_s))
        g = c.get("disarm_guard_s")                    # T12-62: [from, to] s after arming: no take-off command then
        self.disarm_guard_s = (float(g[0]), float(g[1])) if g else None
        self._armed_at = None
        self._rearmed = False
        self.takeoff_alt = float(c.get("takeoff_alt_m", 2.0))
        self.follower = Follower(name, on_ground=True)
        self.follower.slow_tail = bool(c.get("slow_tail", False))
        # the brake keeps the REAL R_SAFE (agents get R_SAFE + a run-time buffer, D57 b)
        self.cpa = CpaBrake(float(params.get("R_SAFE_PASS", params["R_SAFE"])), horizon_s=float(c.get("cpa_horizon_s", 3.0)),
                            path_err_m=float(c.get("cpa_path_err_m", 3.0)),
                            brake_mps2=float(c.get("cpa_brake_mps2", 4.0)), gain_m=float(c.get("cpa_gain_m", 0.5)))
        self.pilot = Pilot(self.follower, self.cpa, hold_m=float(c.get("hold_m", 8.0)),
                           work_alt=float(cfg["survey_alt_m"]) if not c.get("workers_hold", False) else None,
                           worker_band_m=float(c.get("worker_band_m", 6.0)),
                           resume_m=float(c.get("resume_m", 4.0)))
        # Review 2 item 1b: our heartbeat carries the next 3 s of our TRACK (18 B more)
        sizes = cfg["radio"]["size_bytes"]
        self.cfg = dict(self.cfg, radio=dict(self.cfg["radio"], size_bytes=dict(
            sizes, HEARTBEAT=int(sizes["HEARTBEAT"]) + int(sizes.get("HEARTBEAT_T10_EXTRA", 24)))))
        self._gcs_xyz = tuple(plan.gcs_xyz)
        # Review 2 item 2: with conductor.relays = columns a relay flies out to its column
        self._columns = None
        if c.get("relays") == "columns":
            self._columns = list(zip([float(x) for x in c["columns_x"]], [float(f) for f in c["columns_y_frac"]]))
        # the conductor's tracks climb and descend at up to 5 m/s (D64; its own shaping limit);
        # the governor's default vertical cap (3 m/s, the old descent) would make every climb lag
        self.gov.set_vertical_limits(speed_mps=float(c.get("vertical_max_mps", 5.0)),
                                     accel_mps2=float(c.get("vertical_accel_mps2", 2.5)))
        self.cpa_events = []
        self.braking = False
        self.extra.update(ready=False, landed=True, track_seq=-1, track_err_m=0.0, holding=False)

    def heartbeat_payload(self):
        """The heartbeat, plus (Review 2 item 1b) the next 3 s of our TRACK from the heartbeat's
        own time: points at clock + 1, 2, 3 s, as the 18 bytes carry them (0.1 m)."""
        hb = SwapDrone.heartbeat_payload(self)
        clock = hb.get("clock")
        path = self.pilot.path_for_heartbeat(clock) if clock is not None else None
        hb["extra"] = dict(hb.get("extra") or {}, path=as_sent(path, self._gcs_xyz) if path else None)
        return hb

    def slot_xy(self):
        """Where we work before START (the line rests at y = 0). Review 2 item 2: a relay of the
        column layout flies to its column (x fixed; y = fraction x 0 = 0 before START)."""
        if self._columns is not None and self.role == "relay":
            x, f = self._columns[int(self.index)]
            return x, 0.0
        return SwapDrone.slot_xy(self)

    # ----- the radio ------------------------------------------------------------------------
    def messages(self):
        """SwapDrone's messages (T7r2's launch, START, reports...), with our TRACKs taken out
        here: unicast "TRACK", or the GCS's flood fallback COMMAND {"cmd": "TRACK"}."""
        out = []
        for msg in SwapDrone.messages(self):
            p = msg.payload
            is_track = msg.type == "TRACK" or (msg.type == "COMMAND" and isinstance(p, dict) and p.get("cmd") == "TRACK")
            if not is_track:
                out.append(msg)
                continue
            if p.get("to") != self.name:
                continue
            tr = decode_track(p["data"], p["gcs"]) if "data" in p else dict(p, points=np.asarray(p["points"], float))
            if self.follower.on_track(tr):
                self.extra["track_seq"] = self.follower.seq
                if self.team is not None:
                    # T11 item 6 (LOGGING.md: comms are required): the conductor's TRACK, as received
                    pts = np.asarray(tr["points"], float)
                    self.team.comms(self.clock(), "GCS", self.name, "TRACK",
                                    {"seq": tr.get("seq"), "t_start": tr.get("t_start"),
                                     "from": [round(float(v), 1) for v in pts[0]], "to": [round(float(v), 1) for v in pts[-1]],
                                     "land": tr.get("land_k") is not None, "arm": bool(tr.get("arm")),
                                     "relayed_by": list(getattr(msg, "route", []) or [])})
        return out

    # ----- the loop -------------------------------------------------------------------------
    def run(self):
        period = 1.0 / self.rate_hz
        self.set_state("ground")
        if self.role in ("surveyor", "relay") and self.k == 0 and \
                not self.cfg["conductor"].get("launch_by_conductor", False):     # (T12-36: then everyone starts as a spare)
            # a formation drone: T7r2's launch (SwapDrone's code), then hover on the place
            self.wait_for(lambda: self.launch_grant is not None or self.mission_over, "launch grant")
            if self.launch_grant is None:
                self._idle()
                return
            self.begin_sortie(self.launch_grant)
            self.take_off()
            self.fly_out()
            self.set_state("on_station")              # (the GCS STARTs when every place holder says so)
            while not self.stop_event.is_set() and self.follower.seq < 0:
                self.poll()
                now = self.clock()
                if self.t0 is not None and now is not None and now >= self.t0 and not self.extra.get("started"):
                    # START has come: say so as T7r2's drones do (the GCS goes to "sweep" and its
                    # conductor begins; until our first TRACK we hold the place)
                    self.extra["started"] = True
                    self.set_state("sweeping" if self.role == "surveyor" else "on_station")
                    self.log.event(now, "t10_started", node=self.name, t0=round(self.t0, 2))
                self.sleep_sim(period)
            if self.follower.seq < 0:
                return                                   # stopped before the conductor began
            self.follower.on_ground = False
            self.extra.update(landed=False, ready=False)
            self.set_state("flying")
            self.log.event(self.clock(), "t10_follow", node=self.name, seq=self.follower.seq)
        while not self.stop_event.is_set():
            now = self.clock()
            if now is None:
                time.sleep(0.02)
                continue
            self.poll()
            if self.t0 is not None and now >= self.t0 and not self.extra.get("started"):
                # T10 Review 3 item 3c: the conductor now begins when START is DECIDED, so our first
                # TRACK arrives before START and the loop above has ended: say "started" from here
                # (the GCS reads this flag in conductor mode; our state stays "flying")
                self.extra["started"] = True
                self.log.event(now, "t10_started", node=self.name, t0=round(self.t0, 2))
            if self.follower.on_ground:
                self._ground(now)
            else:
                self._air(now)
            self.sleep_sim(period)

    def _ground(self, now):
        d, f = self.drone, self.follower
        pos, _v, _a, mode = f.step(now)
        if mode == "idle":
            if self.extra["ready"]:
                self.extra["ready"] = False
            return
        if not self.extra["ready"]:                      # ARM: armed and GUIDED on the pad
            self.step(d.set_guided())
            self.step(d.arm())
            self._armed_at = now
            self.extra.update(ready=True, landed=False, lift_missed=False)
            self.set_state("ready")
            self.log.event(now, "t10_ready", node=self.name, seq=f.seq)
        # Review 3 item 3a: rearm_before_s before the take-off command, still armed? If not, again
        # (the check comes early enough for the LONGER lead of a re-armed drone)
        # T12-50 (inf_smoke2, drone 26): ARMed 12.5 s before its lift, the autopilot disarmed itself
        # (about 10 s armed on the ground) AFTER the one check: the take-off then went out disarmed
        # and the agent failed. So the check runs on EVERY step from then until the take-off.
        soon = f.sample(now + max(self.takeoff_lead_s, self.takeoff_lead_rearmed_s) + self.rearm_before_s)
        if soon is not None and soon[0][2] > AIRBORNE_Z:
            self._rearm_checked = True
            if not getattr(d.telemetry(), "armed", True):
                self.step(d.set_guided())
                self.step(d.arm())
                self._armed_at = now
                self._rearmed = True
                self.log.event(now, "t10_rearm", node=self.name, seq=f.seq)
        # lift-off: the take-off command goes out takeoff_lead_s before the TRACK leaves the pad
        # (takeoff_lead_rearmed_s if this drone was just armed again)
        ahead = f.sample(now + (self.takeoff_lead_rearmed_s if self._rearmed else self.takeoff_lead_s))
        # T12-46: the lift was missed (its TRACK is already well above the pause at take-off height):
        # stay on the pad; the conductor takes the lift back and grants a new one
        gone = f.sample(now)
        if gone is not None and gone[0][2] > self.takeoff_alt + 4.0:
            if not self.extra.get("lift_missed"):
                self.log.event(now, "t10_lift_missed", node=self.name, seq=f.seq)
            self.extra["lift_missed"] = True
            self.extra["ready"] = False
            f.armed = False                              # (a new ARM TRACK starts the next lift)
            self._rearm_checked = self._rearmed = False
            return
        self.extra["lift_missed"] = False
        if ahead is not None and ahead[0][2] > AIRBORNE_Z:
            armed = getattr(d.telemetry(), "armed", True)
            guard, at = getattr(self, "disarm_guard_s", None), getattr(self, "_armed_at", None)
            if armed and guard and at is not None and guard[0] <= now - at <= guard[1]:
                # T12-62 (inf_pkg2_s2, drone 4k_19, 560 s): armed 10.0 s before its take-off command, the
                # autopilot's own disarm timer (10 s armed on the ground) fired in the same instant: the
                # armed check passed, the take-off was resent to a disarmed drone for 90 s, and the
                # agent's failure ended the mission. No take-off goes out while that timer may fire:
                # wait for it, then arm again (below) and take off late (the pause at take-off height
                # and the missed-lift rule are made for that).
                if not getattr(self, "_takeoff_waits", False):
                    self._takeoff_waits = True
                    self.log.event(now, "t10_takeoff_wait", node=self.name, seq=f.seq, armed_for_s=round(now - at, 1))
                return
            self._takeoff_waits = False
            if not armed:                                # T12-50: never a take-off disarmed
                self.step(d.set_guided())
                self.step(d.arm())
                self._armed_at = now
                self._rearmed = True
                self.log.event(now, "t10_rearm", node=self.name, seq=f.seq)
                return                                   # next step: take off (or the lift is missed)
            self.log.event(now, "takeoff", node=self.name, gps_node=self.name, t10=True)
            self.set_state("taking_off")
            r = d.takeoff(self.takeoff_alt)
            if r is not None and not r:
                # T12-62: a take-off that fails never ends the mission: the drone stays on its pad and
                # says the lift was missed; the conductor takes it back and grants another (T12-46)
                self.log.event(now, "t10_takeoff_failed", node=self.name, seq=f.seq, reason=str(getattr(r, "reason", r))[:200])
                self.extra["lift_missed"] = True
                self.extra["ready"] = False
                f.armed = False
                self._rearm_checked = self._rearmed = False
                self.set_state("ground")
                return
            self.step(d.point_camera_down())
            f.on_ground = False
            self.extra["ready"] = False
            self._rearm_checked = False
            self._rearmed = False
            self.set_state("flying")

    def heard(self):
        """Every other drone as its last heartbeat told us: (name, sent at, position, velocity,
        path, track_err_m) for the CPA brake (Pilot / CpaBrake)."""
        out = []
        for n in self.table.names():
            if n in (self.name, GCS):
                continue
            e = self.table.get(n)
            if e is None:
                continue
            ex = e.extra or {}
            out.append((n, e.sent_t, (e.x, e.y, e.z), (e.vx, e.vy, e.vz), ex.get("path"), ex.get("track_err_m")))
        return out

    def camera_by_height(self, z):
        """T12-47: the detector is on while we are at the work height (on our place, beside it or coming
        into it), off elsewhere. T7r2 / T9 switched it by the state "sweeping"; a drone that flies
        TRACKs is always "flying", so in a conductor mission nothing was ever looked for."""
        if self.detector is None:
            return
        want = abs(z - float(self.cfg["survey_alt_m"])) <= float(self.cfg["conductor"].get("camera_band_m", 6.0))
        if want and not self.detector.active:
            self.detector.active = True
            self.log.event(self.clock(), "t10_camera", node=self.name, on=True)
        elif not want and self.detector.active:
            self.detector.finish()                       # (closes the open sightings)
            self.detector.active = False
            self.log.event(self.clock(), "t10_camera", node=self.name, on=False)

    def _air(self, now):
        d, f = self.drone, self.follower
        own = self.own_position()
        self.camera_by_height(float(own[2]))
        action, pos, vel, acc, info = self.pilot.step(now, own, self.own_velocity(), self.heard())
        self.extra["track_err_m"] = round(f.tracking_error(now, own), 1)
        if self.extra.get("holding") != self.pilot.holding:
            self.extra["holding"] = self.pilot.holding
            self.log.event(now, "t10_hold" if self.pilot.holding else "t10_resume", node=self.name,
                           err_m=self.extra["track_err_m"])
        if action == "land":
            if self.state != "landing":
                self.set_state("landing")
                self.step(d.set_mode("LAND"))
                self.log.event(now, "t10_land", node=self.name, at=[round(c, 1) for c in pos])
            t = d.telemetry()
            if not t.armed:                              # touchdown: the autopilot disarmed
                f.landed()
                self.extra.update(landed=True, ready=False, track_err_m=0.0, holding=False)
                self.set_state("ground")
                self.log.event(now, "t10_landed", node=self.name)
            return
        if action == "brake":
            # the drone's one own rule (design R7): never expected to fire; each firing is a conductor bug
            if not self.braking:
                self.cpa_events.append((now, info))
                self.log.event(now, "t10_cpa_brake", node=self.name, other=info[0], d_min_m=round(info[1], 1),
                               t_cpa_s=round(info[2], 1), conductor_bug=True)
            self.braking = True
            self.step(self.gov.brake())
            return
        self.braking = False
        if action == "hold" or pos is None:              # no chasing (1c) / the TRACK ran out
            self.step(self.gov.brake())
            return
        self.step(self.gov.send(float(pos[0]), float(pos[1]), float(pos[2]),
                                velocity=tuple(float(c) for c in vel),
                                acceleration=tuple(float(c) for c in acc[:2])))
