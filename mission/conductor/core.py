"""
core.py - the CONDUCTOR (task T10 part A, D70; design docs/plans/T10_CONDUCTOR.md).

One object at the GCS owns the future of every drone:

    R[name]   the drone's COMMITTED TRACK: a 3D point for every grid step (0.5 s) from before
              START to after the end of the mission. On the ground the track is its pad at z = 0.
    tick(t, heartbeats) -> {name: TRACK}
              called once per sim second. It runs the strategic layer (jobs.py), tries the grants
              (grants.py), re-certifies the waits beside (R6), watches all tracks (R8), handles
              late and silent drones (design 6), and returns for every airborne or preparing
              drone the next snip_s of ITS OWN track - the only thing a drone ever flies.

The COMMIT RULE (R2): what was returned by tick() is never changed afterwards. commit() only
writes grid steps after the last one streamed to that drone; anything else is counted as a
violation (must stay 0) and not written.

Honest autonomy (CLAUDE.md rule 12): the conductor decides from its own committed tracks and
from the heartbeats it is given (what the GCS heard over the radio model). It reads no ground
truth and no Fleet positions.

A heartbeat, as the conductor reads it (any missing key is simply not used):
    {"t": sim s it was sent, "pos": (x, y, z), "ready": armed + GUIDED on its pad,
     "landed": on the ground and disarmed, "track_seq": int, "track_err_m": float}
A TRACK, as the conductor returns it (Dev 2's mission/messages.py packs it, design 5):
    {"seq": int, "t_start": sim s of the first point, "dt": grid step, "points": (K, 3) array,
     "arm": True while the drone should arm / stay GUIDED on its pad,
     "land_k": index of the first point at which the drone switches to LAND, or None}
"""
import math

import numpy as np

from mission.conductor.checks import Checker, pair_min
from mission.conductor.geometry import Geometry
from mission.conductor.grants import Grants
from mission.conductor.jobs import Jobs
from mission.conductor.override import Override, Rejoin
from mission.conductor.respace import Respace

AIRBORNE = ("work", "out", "above", "home", "descend")


class Conductor(Grants, Jobs, Override, Rejoin, Respace):

    def __init__(self, sp, spares, cfg, params, man, log=None):
        """sp: T9's SwapPlanner (geometry, builders; its roster = the formation, its takeoff =
        the formation's take-off times, its t0 = START). spares: {name: pad (x, y)} the drones
        on the ground. cfg: the config already in conductor form (geometry.conductor_cfg)."""
        self.sp, self.sc, self.g, self.plan = sp, sp.sc, sp.grid, sp.plan
        self.cfg, self.params, self.c = cfg, params, cfg["conductor"]
        self.geo = Geometry(sp, cfg, man)
        self.n, self.ts = self.geo.n, self.geo.ts
        self.t_start, self.t_end = sp.t0, sp.end_t
        self.n_fixes = len(self.geo.fixes)            # (T12-48: the convoy's end points follow the hold fixes)
        self.geo.fixes = self.geo.fixes + [(float(self.geo.gcs[0] + dx), float(self.geo.gcs[1] + dy))
                                           for dx, dy in ((self.c.get("end_points_from_gcs") or []) if self.c.get("recall_convoy", False) else [])]
        self.snip = float(self.c["snip_s"])
        self.K = int(round(self.snip / self.g.dt)) + 1               # points per TRACK (the committed part)
        # T12-57: a TRACK also carries the next track_ahead_s of the plan AS IT STANDS (not committed: a
        # later TRACK may change it). A drone whose TRACKs arrive late flies on along it instead of
        # slowing down alone (inf_smoke3: TRACKs 4-5 s late to the far lanes broke the launch).
        self.K_ahead = int(round(float(self.c.get("track_ahead_s") or 0.0) / self.g.dt))
        self.track_s = (self.K + self.K_ahead - 1) * self.g.dt
        self._log = log
        self.events = []
        # --- the drones
        self.R, self.state, self.pad, self.takeoff, self.ready_t = {}, {}, {}, {}, {}
        self.holder, self.pos_of, self.sorties = {}, {}, {}
        # T12-36 (launch_by_conductor): the conductor does the LAUNCH too. Every place starts empty and
        # every drone on its pad; the places are filled one after the other by ordinary checked
        # lifts (relays near to far, then the lanes west to east, launch_gap_s apart), each a
        # take-over of an empty place. No separate launch phase, no START to wait for: the line
        # sweeps from t_start and the drones join it. (The old launch, T7r2's, lost drones' radio in
        # the 1 km layout and never reached START; and it sent the whole formation up within two
        # minutes, so that all its batteries ended together.)
        self.launching = bool(self.c.get("launch_by_conductor", False))
        for pos in self.geo.positions():
            n = sp.roster[pos[0]][pos[1]]
            if self.launching:
                self.pad[n] = self.geo.spawn_pad[n]
                self.R[n] = self._ground(self.pad[n])
                self.state[n] = "ground"
                self.ready_t[n] = 0.0
                self.sorties[n] = []
                continue
            self.R[n] = self.geo.place(pos).copy()
            self.state[n] = "work"
            self.holder[pos], self.pos_of[n] = n, pos
            self.takeoff[n] = float(sp.takeoff[n])
            self.pad[n] = self.geo.spawn_pad[n]
            self.sorties[n] = [[self.takeoff[n], None]]
        for n, p in spares.items():
            self.pad[n] = tuple(p)
            self.R[n] = self._ground(self.pad[n])
            self.state[n] = "ground"
            self.ready_t[n] = 0.0
            self.sorties[n] = []
        self.names = sorted(self.R)
        # T12-38: drones WITHOUT a camera (the manifest's vehicle type says so; conductor.camera_free_last
        # = the last N of the manifest for the dry tools) work as relays only: a surveyor's place is
        # never given to one. Relay jobs take them first, so the camera drones stay for the lanes.
        vs = sorted(man["vehicles"], key=lambda v: int(v.get("index", 0)))
        self.nocam = {v["name"] for v in vs if "nocam" in str(v.get("type", "")).lower()
                      or not any(str(x.get("kind", "")).startswith("camera")
                                 for x in ((v.get("capabilities") or {}).get("sensors") or [{"kind": "camera"}]))}
        if not self.c.get("camera_by_type", True):
            self.nocam = set()                           # (a camera-off check of the flying: types are not looked at)
        k_last = int(self.c.get("camera_free_last") or 0)
        if k_last > 0:
            self.nocam |= {v["name"] for v in vs[-k_last:]}
        self.sent = {n: -1 for n in self.names}      # last grid step streamed to each drone
        self.seq = {n: 0 for n in self.names}
        self.ready = {}                              # name -> True once it reported READY (prepare step)
        self.ops = []                                # booked pad low windows (pad, from, to, name)
        self.fix_of, self.land_pad, self.land_t = {}, {}, {}
        self.recall_q, self.recall_next = None, 0.0
        self.jobs, self._lead, self._over = [], {}, {}
        self._out_tab = {}                   # (T12-15: the trip out by lift phase, per position)
        self._home_tab, self._slots = {}, {}  # (T12-18: the trip home by handover phase; the arrival slots)
        self.need = sp.end_need()
        ep = self.c.get("end_recall")
        if ep:
            # T12-29: how long each place's last drone must really last. The recall at the mission end
            # goes east to west, then the relays far to near, one grant every few tens of seconds
            # (measured in batches k30-k36: the east lane is recalled about 60 s after the end, each next
            # place about 35 s later); T7r2's landing model, made for the two-sortie trickle, was 100
            # to 300 s short for the west lanes and the relays, whose last drones then ran over.
            lanes = sorted((p for p in self.geo.positions() if p[0] == "surveyor"), key=lambda p: -p[1])
            relays = sorted((p for p in self.geo.positions() if p[0] == "relay"), key=lambda p: -p[1])
            for rank, pos in enumerate(lanes + relays):
                self.need[pos] = sp.end_t + float(ep[0]) + rank * float(ep[1]) + \
                    sp.home_time(*pos) + self.sc.reserve_s
        self.late_since, self.last_hb, self.silent = {}, {}, set()
        # T12 Review 2 item 4 (losses): drones declared lost, the places they left empty, and
        # lost drones that spoke again (sent home on a fresh track)
        self.lost, self.vacant, self.back, self.lost_i = set(), {}, {}, {}
        # (respace.py) lanes suspected lost, when a vacant lane's refill begins, the lanes' own x
        self.suspect, self.restore_at = set(), {}
        self._respace_next, self._respace_why = -1e9, None
        self.lane_x0 = {k: float(x) for k, x in self.geo.plan.lane_x.items()}
        if self.launching:
            for pos in self.geo.positions():
                self.vacant[pos] = self.t_start
        self.pending, self.last_pos, self.ovr_until = {}, {}, {}     # the emergency override (override.py)
        self.path_of, self.rejoin_try = {}, {}                       # holding drones (override.py, Rejoin)
        self.metrics = dict(grants_lift=0, grants_handover=0, grants_descent=0, grants_recall=0,
                            refused_lift=0, refused_handover=0, refused_descent=0, refused_recall=0,
                            commit_violations=0, jobs_late=0, watch_warnings=0, cert_lost=0, ticks=0)
        self.c["_r_safe"] = float(params["R_SAFE"])          # (for geometry.side_options, T12-23)
        self.chk = Checker(self.geo, self.names, sep_m=float(params["R_SAFE"]) + float(self.c["margin_m"]),
                           air_z=float(cfg["fleet"]["airborne_above_m"]),
                           hop_m=float(cfg["planner"]["hop_margin"]) * float(params["R_COMM"]),
                           pad_sep_m=float(self.plan.pad_sep_m))
        self.chk.load(self.R)
        for pos in self.geo.positions():             # the leads are found once, here, not inside a tick
            self.lead(pos)
            if self.c.get("lead_by_phase", False):
                self.out_table(pos)                  # (T12-15: built at the start, not in a tick)
            if self.c.get("timetable", False):
                self.home_table(pos)                 # (T12-18)
                self.slots(pos)
            self.sp.home_time(*pos)                  # (T9's trip-home times too: kept by the planner)
        self._lift_budget = int(self.c["options_per_tick"])
        self._desc_budget, self._desc_cur = int(self.c["descent_checks_per_tick"]), {}
        self.started = False

    # ------------------------------------------------------------------ small helpers
    def i(self, t):
        return self.geo.i(t)

    def _ground(self, pad):
        a = np.zeros((self.n, 3))
        a[:, 0], a[:, 1] = pad
        return a

    def log(self, t, s):
        self.events.append((round(t, 1), s))
        if self._log:
            self._log(t, s)

    def commit(self, name, cand, i_from):
        """Write `cand` into `name`'s committed track from grid step i_from on. THE COMMIT RULE:
        steps already streamed are never written (a try is counted and cut off)."""
        # (a smoothed candidate may differ a little before i_from: it is written from there,
        #  but never into what was streamed)
        lo = max(self.sent[name] + 1, i_from - self.chk.back, 0)
        if lo < i_from:
            d = np.nonzero(np.abs(cand[lo:i_from] - self.R[name][lo:i_from]).max(axis=1) > 1e-9)[0]
            if len(d):
                i_from = lo + int(d[0])
        if i_from <= self.sent[name]:
            self.metrics["commit_violations"] += 1
            self.log(self.ts[i_from], f"!! commit rule: a change of {name[-2:]} before what was streamed was cut off")
            i_from = self.sent[name] + 1
        self.R[name][i_from:] = cand[i_from:]
        self.chk.load(self.R)

    # ------------------------------------------------------------------ one tick
    def tick(self, t, heartbeats=None):
        """One conductor step at sim time t. Returns {name: TRACK} for every airborne or
        preparing drone."""
        hb = heartbeats or {}
        if not self.started:
            self.started = True
            i0 = self.i(t)
            for n in self.names:
                self.sent[n] = max(self.sent[n], i0)
        self.metrics["ticks"] += 1
        i_new = self.i(t + self.snip)                # grants take effect from here (after what was streamed)
        self.hear(t, hb, i_new)
        self.override(t, hb)                         # (the one exception to the commit rule: override.py)
        self.rejoin(t, hb)                           # (a drone that holds gets its path back from where it is)
        self.respace(t, i_new)                       # (T12 Review 2 item 4: the lanes close a lost surveyor's gap)
        if i_new >= self.n - 2:                      # the end of the planning grid: nothing more to grant
            return self.stream(t)
        if t < self.t_end:
            self.plan_jobs(t)
        self.grant_descents(t, i_new)                # first: a landing frees a fix and a pad
        self.prepare_spares(t)
        self.grant_lifts(t, i_new)
        self.grant_handovers(t, i_new)
        self.certify(t, i_new)
        if t >= self.t_end:
            self.recall(t, i_new)
        self.lateness(t, hb, i_new)
        if int(round(t)) % max(1, int(float(self.c["watch_every_s"]))) == 0:
            self.watch(t, i_new)
        return self.stream(t)

    # ------------------------------------------------------------------ what the heartbeats say
    def hear(self, t, hb, i_new):
        """READY (prepare step), touchdowns, and drones that went silent (design 6)."""
        c = self.c
        for n, h in hb.items():
            if n not in self.state:
                continue
            self.last_hb[n] = float(h.get("t", t))
            if self.state[n] == "prep" and h.get("ready"):
                self.ready[n] = True
            if self.state[n] == "descend" and h.get("landed") and t >= self.land_t.get(n, math.inf):
                self.on_landed(n, t, i_new)
        self.missed_lifts(t, hb, i_new)
        for k, n in enumerate(self.names):
            quiet = t - self.last_hb.get(n, t)
            if self.state[n] in AIRBORNE and n in self.last_hb and quiet > float(c["silent_s"]):
                if n not in self.silent:
                    self.silent.add(n)
                    self.metrics["silent_drones"] = self.metrics.get("silent_drones", 0) + 1
                    self.log(t, f"!! {n[-2:]} silent for {quiet:.1f} s: its track is now a keep-out tube")
                self.chk.tube[k] = min(float(c["tube_max_m"]), float(c["tube_mps"]) * quiet)
            elif n in self.silent:
                self.silent.discard(n)
                self.chk.tube[k] = 0.0
        self.losses(t, hb, i_new)

    def missed_lifts(self, t, hb, i_new):
        """T12-46: a drone still on its pad although its track has been in the air for a while missed its
        lift: the lift is taken back (its track is on the pad from what was streamed on), and its job is
        planned again. T12-45: a drone that lands late keeps its pad window."""
        for n, h in hb.items():
            st = self.state.get(n)
            # (only on the drone's OWN word that it stays: one that is late but already taking off must
            #  not be taken for one on its pad)
            if st == "out" and h.get("lift_missed") and "pos" in h and float(h["pos"][2]) < self.chk.air_z and \
                    t - float(h.get("t", t)) < 2.0:
                a = max(i_new, self.sent[n] + 1)
                self.R[n][a:] = (self.pad[n][0], self.pad[n][1], 0.0)
                self.chk.load(self.R)
                self.state[n] = "ground"
                self.ready.pop(n, None)
                self.ready_t[n] = t + 8.0
                if self.sorties[n] and self.sorties[n][-1][1] is None:
                    self.sorties[n].pop()
                for j in self.jobs:
                    if j.get("spare") == n and j["state"] in ("out", "above"):
                        j.update(state="planned", spare=None, last_why=None, cursor=0, spare_lost=True)
                        self.restore_at.pop(j["pos"], None)
                self.metrics["missed_lifts"] = self.metrics.get("missed_lifts", 0) + 1
                self.log(t, f"!! MISSED LIFT {n[-2:]}: still on its pad, its track is in the air; the lift is taken back")
            elif st in ("ground", "prep") and "pos" in h and float(h["pos"][2]) > self.chk.air_z + 1.0 and \
                    not h.get("landed") and t - float(h.get("t", t)) < 2.0:
                # a STRAY: heard in the air while the plan has it on its pad. Its place in the air is
                # reserved at once and it is sent home (losses(), as a lost drone that came back)
                self.state[n] = "lost"
                self.lost.add(n)
                self.lost_i[n] = self.i(t)               # (it was streamed nothing: reserved from now)
                for j in self.jobs:
                    if j.get("spare") == n and j["state"] in ("prep", "out", "above"):
                        j.update(state="planned", spare=None, last_why=None, cursor=0, spare_lost=True)
                self.metrics["strays"] = self.metrics.get("strays", 0) + 1
                self.log(t, f"!! STRAY {n[-2:]}: heard at {float(h['pos'][2]):.0f} m, the plan had it on its pad; its place is reserved")
            elif st == "descend" and not h.get("landed"):
                self.ops = [(p, a, max(b, t + 10.0) if m == n and b < t + 10.0 and a <= t else b, m) for p, a, b, m in self.ops]

    # ------------------------------------------------------------------ losses (T12 Review 2 item 4)
    def losses(self, t, hb, i_new):
        """A drone silent for lost_s is declared LOST - unless most of the fleet is silent too (then
        it is the GCS's own radio, and nothing is declared). Until then its committed track stays
        reserved as a keep-out tube (hear). When lost:
          * its track no longer blocks anything from what was streamed on;
          * a place it held is VACANT: one job sends one spare there (jobs.plan_vacant);
          * a spare on its way: its job is planned again with another spare;
          * a drone on its way home: its hold fix and pad are free again.
        A lost drone that is heard again is told to go HOME on a fresh track from where it is;
        the spare sent for its place stays."""
        c = self.c
        air = [n for n in self.names if self.state[n] in AIRBORNE]
        heard = [n for n in air if t - self.last_hb.get(n, t) <= float(c["silent_s"])]
        gcs_deaf = len(air) >= 2 and len(heard) < 0.5 * len(air)
        self.suspicion(t, hb, gcs_deaf)
        for n in air:
            quiet = t - self.last_hb.get(n, t)
            if n in self.lost or gcs_deaf or quiet <= float(c.get("lost_s", 12.0)):
                continue
            self.lost.add(n)
            st = self.state[n]
            pos = self.pos_of.pop(n, None)
            if pos is not None and self.holder.get(pos) == n:
                self.holder.pop(pos)
                self.vacant[pos] = t
            for j in self.jobs:
                if j.get("spare") == n and j["state"] in ("prep", "out", "above"):
                    j.update(state="planned", spare=None, H0=None, last_why=None, spare_lost=True)
                    j.pop("recalling", None)
                if pos is not None and j["pos"] == pos and j["state"] in ("planned", "prep", "out", "above"):
                    j["vacant"] = True                # (the job under way for that place now fills a gap)
            self.fix_of.pop(n, None)
            self.land_pad.pop(n, None)
            self.land_t.pop(n, None)
            self.path_of.pop(n, None) if hasattr(self, "path_of") else None
            if self.recall_q:
                self.recall_q = [q for q in self.recall_q if q != ("spare", n) and q != ("pos", pos)]
            self.state[n] = "lost"
            k = self.idx_of(n)
            self.chk.tube[k] = 0.0
            self.silent.discard(n)
            a = max(i_new, self.sent[n] + 1)
            self.lost_i[n] = a
            self.R[n][a:] = (self.R[n][a - 1][0], self.R[n][a - 1][1], 0.0)   # (gone: it reserves nothing more)
            self.chk.load(self.R)
            if self.sorties[n] and self.sorties[n][-1][1] is None:
                self.sorties[n][-1][1] = t
            self.metrics["lost_drones"] = self.metrics.get("lost_drones", 0) + 1
            self.log(t, f"!! LOST {n[-2:]} (was {st}{' at ' + str(pos) if pos else ''}): silent for {quiet:.0f} s")
        # a lost drone that speaks again: home on a fresh track from where it is
        for n in list(self.lost):
            h = hb.get(n)
            if h is None or t - float(h.get("t", -1e9)) > float(c["silent_s"]) or h.get("landed"):
                continue
            if float(h["pos"][2]) <= self.chk.air_z:
                continue
            if n not in self.back:
                self.back[n] = t
                self.log(t, f"!! {n[-2:]} is BACK after being declared lost: it is sent home")
            # (where it is: it stands there until granted. It was sent no TRACK while lost, so the
            #  part of its track we had written off - "on the ground" - is put back to where it hovers)
            a = min(self.lost_i.get(n, i_new), max(i_new, self.sent[n] + 1))
            self.R[n][a:] = tuple(float(v) for v in h["pos"])
            self.chk.load(self.R)
            for fix in self.free_fixes()[:3]:
                try:
                    cand, t_fix = self.out_home_track(n, self.ts[i_new], fix)
                except Exception:
                    break
                if not self.repair(cand, i_new, self.i(t_fix) + 2):
                    continue
                # (its own radio on the way is not asked for: it may stand where the line left it,
                #  out of reach except for the moment we heard it; standing there is no better. Its
                #  flight home can only add links for the others, never cut one.)
                ok, _why = self.chk.ok(n, cand, i_new, self.n, radio=False)
                if ok:
                    self.commit(n, cand, i_new)
                    self.state[n] = "home"
                    self.fix_of[n] = fix
                    self.lost.discard(n)
                    self.sorties[n].append([self.back[n], None])
                    self.metrics["lost_back_home"] = self.metrics.get("lost_back_home", 0) + 1
                    self.log(t, f"BACK-HOME {n[-2:]}: home from where it is to fix {fix}")
                    break

    def idx_of(self, n):
        return self.chk.idx[n]

    def on_landed(self, n, t, i_new):
        """Touchdown heard: the drone is a spare on that pad after the battery swap (D64 b)."""
        pad = self.land_pad.pop(n)
        self.land_t.pop(n, None)
        self.pad[n] = pad
        self.state[n] = "ground"
        self.ready.pop(n, None)
        self.ready_t[n] = t + self.sc.swap_s
        if self.sorties[n] and self.sorties[n][-1][1] is None:
            self.sorties[n][-1][1] = t
        self.R[n][max(i_new, self.sent[n] + 1):] = (pad[0], pad[1], 0.0)
        self.chk.load(self.R)
        self.log(t, f"LANDED {n[-2:]} on {pad}")

    # ------------------------------------------------------------------ lateness (design 6)
    def lateness(self, t, hb, i_new):
        """A drone more than late_m off its committed track for more than late_s: its future is
        RE-TIMED from where it is - the same path flown later by the time it is behind, the delay
        melting away over a catch-up stretch if the path allows (or kept, when the track ends in
        a standing wait) - checked like any grant and committed after what was streamed. If no
        option passes, nothing changes (it keeps chasing its track) and it is tried again."""
        c = self.c
        for n, h in hb.items():
            if n not in self.state or self.state[n] not in AIRBORNE or "pos" not in h:
                continue
            if (h.get("holding") or n in self.path_of) and c.get("rejoin", False):
                continue                              # (rejoin() deals with a drone that holds)
            th = float(h.get("t", t))
            p = np.asarray(h["pos"], float)
            if np.linalg.norm(p - self.R[n][self.i(th)]) <= float(c["late_m"]):
                self.late_since.pop(n, None)
                continue
            self.late_since.setdefault(n, th)
            if th - self.late_since[n] < float(c["late_s"]) or t < getattr(self, "_late_try", {}).get(n, 0.0):
                continue
            self.metrics["late_drones"] = self.metrics.get("late_drones", 0) + 1
            # how far behind along its own track is it? (the past track point nearest to it)
            a = max(0, self.i(th) - int(60.0 / self.g.dt))
            seg = self.R[n][a:self.i(th) + 1]
            k_lag = (len(seg) - 1) - int(np.argmin(np.linalg.norm(seg - p, axis=1)))
            done = False
            if k_lag > 0:
                # melt the delay over 4x, 8x, ... its length; or keep it. T12-40: long stretches too (at
                # 14 m/s with a 14.6 m/s limit only 1/24 or less fits), and the delay is KEPT only when the
                # track ends standing still (a hold fix, a pad). A spare's track ends following its place or
                # its worker, which never stops: "kept" left it that far behind for ever, its take-over was
                # refused, and with a 4 s late lift-off the whole launch stood still.
                ends_still = float(np.linalg.norm(self.R[n][-1] - self.R[n][max(0, self.n - 41)])) < 0.5 and \
                    self.state[n] not in ("out", "above", "work")
                for stretch in (4, 8, 16, 24, 32, 48) + ((0,) if ends_still or not c.get("late_never_keep", True) else ()):
                    cand = self.R[n].copy()
                    idx = np.arange(i_new, self.n)
                    m = stretch * k_lag
                    lag = np.full(len(idx), float(k_lag)) if m == 0 else \
                        np.clip(k_lag * (1.0 - (idx - i_new) / m), 0.0, k_lag)
                    src = idx - lag
                    lo = np.floor(src).astype(int)
                    w = (src - lo)[:, None]
                    cand[i_new:] = self.R[n][lo] * (1 - w) + self.R[n][np.minimum(lo + 1, self.n - 1)] * w
                    ok, why = self.chk.ok(n, cand, i_new, self.n, radio_step=8, join=False)
                    if ok:
                        self.commit(n, cand, i_new)
                        self.metrics["late_retimed"] = self.metrics.get("late_retimed", 0) + 1
                        self.log(t, f"LATE {n[-2:]}: {k_lag * self.g.dt:.1f} s behind, future re-timed "
                                    f"({'delay kept' if m == 0 else f'caught up over {m * self.g.dt:.0f} s'})")
                        done = True
                        break
            if not done:
                self.metrics["late_refused"] = self.metrics.get("late_refused", 0) + 1
            self._late_try = getattr(self, "_late_try", {})
            self._late_try[n] = t + 5.0
            self.late_since.pop(n, None)

    # ------------------------------------------------------------------ the WATCH (R8)
    def watch(self, t, i_new):
        """All committed tracks pairwise over the next watch_ahead_s. With the commit rule and
        the grants' checks it can find nothing; it is the alarm that proves it."""
        a, b = i_new, self.i(t + float(self.c["watch_ahead_s"]))
        if b <= a:
            return
        A = self.chk.B[:, a:b].transpose(1, 0, 2)
        d, i, j, ti = pair_min(A, self.chk.Bair[:, a:b].T)
        if d < self.chk.sep_m - 1e-6:
            # (waits beside are certified only cert_ahead_s ahead: R6 retreats them in time; a
            #  warning counts when the pair is inside what R6 already certified)
            soon = a + ti <= self.i(self.ts[a] + float(self.c["cert_ahead_s"]))
            # (exactly: a waiting spare's own track counts only as far as R6 has certified it)
            for jb in self.jobs:
                if jb["state"] in ("out", "above") and jb.get("spare") in (self.names[i], self.names[j]):
                    soon = soon and a + ti < jb["cert_to"]
            key = "watch_warnings" if soon else "watch_far"
            self.metrics[key] = self.metrics.get(key, 0) + 1
            if soon:
                self.metrics["watch_worst_m"] = round(min(self.metrics.get("watch_worst_m", 1e9), d), 1)
                self.log(t, f"!! WATCH: {self.names[i][-2:]} and {self.names[j][-2:]} {d:.1f} m at {self.ts[a + ti]:.0f}")

    # ------------------------------------------------------------------ the stream (R2)
    def stream(self, t):
        """The next snip_s of every airborne or preparing drone's own track. What is returned
        here is committed for ever."""
        i_a = self.i(t)
        out = {}
        for n in self.names:
            st = self.state[n]
            self.sent[n] = max(self.sent[n], min(self.n - 1, i_a + self.K - 1))
            if st in ("ground", "lost"):
                continue
            K = self.K + self.K_ahead
            pts = self.R[n][i_a:i_a + K]
            if len(pts) < K:
                pts = np.vstack([pts, np.repeat(pts[-1:], K - len(pts), axis=0)])
            land_k = None
            if st == "descend":
                k = int(math.ceil((self.land_t[n] - self.ts[i_a]) / self.g.dt - 1e-9))
                land_k = max(0, k) if k < self.K else None
            self.seq[n] += 1
            out[n] = {"seq": self.seq[n], "t_start": float(self.ts[i_a]), "dt": self.g.dt, "points": pts.copy(),
                      "arm": st == "prep" or (st == "out" and pts[0, 2] <= self.chk.air_z), "land_k": land_k,
                      # T12-10: a working drone says so in its TRACK (relays work on two heights in the
                      # 1 km world, one of them a transit layer: the height alone no longer tells)
                      "work": st == "work"}
        return out

    # ------------------------------------------------------------------ the end
    def all_down(self, t):
        """Mission over: the recall list is empty and every drone is on a pad."""
        return t >= self.t_end and self.recall_q is not None and not self.recall_q and \
            all(self.state[n] in ("ground", "prep", "lost") for n in self.names)

    def report(self):
        """Counters for the report: grants and refusals (by grant and reason), R6, the WATCH."""
        done = [j for j in self.jobs if j["state"] == "done"]
        return dict(self.metrics, handovers_done=len(done), jobs=len(self.jobs),
                    refusals=dict(sorted(self.chk.refusals.items(), key=lambda kv: -kv[1])))
