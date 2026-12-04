"""
swap_gcs.py - the GCS agent of task T9 (D53): in-flight battery swaps.

It is the T7r2 GCS (mission/agents/sortie_gcs.py) for the launch, START, losses and the final
trickle recall, with ONE sortie: the line sweeps from START until the mission ends, and the
positions are handed over in the air following the planner's schedule (mission/swap_plan.py):

  JOB       at the job's launch time (the plan's, moved by how much later START really came),
            to the planned spare - or, if it is not ready on its pad (lost, late), to the next
            ready spare (logged "job_repair").
  HANDOVER  once the spare reports "in_place" and the planned handover time has come: the duty
            passes; the roster (who holds which lane / relay key) gets a new version.
  ROSTER    in our heartbeat (versioned); every drone passes it on.

Mission end (task §3): after the 10th report (or the lab end time) RECALL: every drone at work
stops at the line's next turn; spares on their way out stop where they are; drones already on
their way home land on their booked pads. Then GO HOME one at a time: spares in transit first
(nearest the GCS first), then the line east to west, relays last (D32 trickle).
"""

import math

import mission.agents.sortie_gcs as _sortie_gcs
from mission.agents.sortie_gcs import SortieGcs
from mission.agents.swap import HOME_STATES, OUT_STATES, SWAP_AIRBORNE
from mission.swaps import SwapCfg
from mission.sweep import LineSchedule

# The T7r2 loss watcher judges silence only for drones in an airborne state: it must know the T9
# states too (a spare on its way out is airborne). A superset: the T7r2 drones never use them.
_sortie_gcs.AIRBORNE_STATES = SWAP_AIRBORNE
from mission.pads import can_pair

GROUND = (None, "ground", "ready", "landed", "swapping")
# T9-153: go-home numbers after the mission end start here (above every swap job's number; a drone
# with no number at all counts as 10^6, see SwapDrone.trickle_rank)
END_RANK_BASE = 100000
# A relay still occupies its place in the chain in these states ("leaving" = climbing out of it)
RELAY_PLACE_STATES = ("leaving", "on_station", "joining", "in_place")


def earlier_pending(jobs, j):
    """T9-126: is there a job for j's position, planned to hand over before j, that has not
    handed over yet (planned or sent)? Then j is not this position's next relief."""
    return any(o is not j and o["kind"] == j["kind"] and o["pos"] == j["pos"] and
               o.get("status") in ("planned", "sent") and o["handover_t"] < j["handover_t"]
               for o in jobs)


class ConductorHook:
    """T10 (D70), mission.mode conductor: the GCS runs the CONDUCTOR (mission/conductor/).

    From START on, once per sim second, the hook gives the conductor what the GCS HEARD (its
    neighbour table: every drone's last heartbeat - honest autonomy, CLAUDE.md rule 12) and
    sends each airborne or preparing drone the TRACK the conductor returns: the next 6 s of that
    drone's own coordinates. In this mode the GCS sends no JOB, HANDOVER, PACE or HOLD: the
    drones only follow their TRACKs (mission/agents/follower.py, Dev 2).

    What a drone's heartbeat must carry for the conductor (in `extra`; design 5):
        ready      True once armed and GUIDED on its pad after a TRACK with the ARM flag
        landed     True once on the ground and disarmed after a LAND
        track_seq, track_err_m   the last TRACK held and the tracking error (logged)
    """

    def __init__(self, gcs, cfg, params, manifest):
        self.gcs, self.cfg, self.params, self.manifest = gcs, cfg, params, manifest
        self.conductor = None
        self.next_tick = None
        self.tick_s = float(cfg["conductor"]["tick_s"])
        self.sent = 0

    def begin(self, now, t0, takeoff):
        """START has happened: build the conductor from the real START and take-off times."""
        from mission.conductor import Conductor
        from mission.conductor.geometry import build_planner
        sp, spares, ccfg = build_planner(self.cfg, self.params, self.manifest, takeoff=takeoff, t0=t0)
        log = self.gcs.log
        old = self.conductor
        self.conductor = Conductor(sp, spares, ccfg, self.params, self.manifest,
                                   log=lambda t, s: log.event(t, "conductor", node=self.gcs.name, text=s))
        if old is not None:
            # START was postponed and the conductor is built again for the new START: its TRACKs
            # must carry on from the old sequence numbers (a drone keeps only the NEWEST TRACK)
            for n in self.conductor.names:
                self.conductor.seq[n] = max(self.conductor.seq[n], old.seq.get(n, 0))
        from mission.conductor.clock import PlanClock
        self.clock = PlanClock(self.conductor, log=lambda t, s: log.event(t, "conductor", node=self.gcs.name, text=s))   # (T12-44)
        self.t0 = float(t0)
        self.next_tick = math.ceil(now)
        log.event(now, "conductor_start", node=self.gcs.name, t0=round(t0, 1), end_t=round(sp.end_t, 1),
                  drones=len(self.conductor.names))

    def heard(self):
        """{name: heartbeat} from the GCS's neighbour table, in the conductor's words."""
        out = {}
        for n in self.conductor.names:
            e = self.gcs.table.get(n)
            if e is None:
                continue
            x = e.extra or {}
            out[n] = {"t": e.sent_t, "pos": (e.x, e.y, e.z), "ready": bool(x.get("ready")),
                      "landed": bool(x.get("landed")), "track_seq": x.get("track_seq"),
                      "track_err_m": x.get("track_err_m"), "holding": bool(x.get("holding")),
                      "lift_missed": bool(x.get("lift_missed"))}
        return out

    def cycle(self, now):
        """Run the ticks that are due and send their TRACKs. Returns True once the mission has
        ended and every drone is on a pad."""
        c = self.conductor
        if c is None:
            return False
        while self.next_tick is not None and now >= self.next_tick:
            t = self.next_tick
            self.next_tick = t + self.tick_s
            if now - t > 2.0 * self.tick_s:
                continue                                 # (the GCS loop was held up: old ticks are skipped, not replayed)
            for n, msg in self.clock.tick(t, self.heard()).items():
                self.gcs.send_track(n, msg, now)
                self.sent += 1
        return self.clock.all_down(now)

    def end(self, now):
        """The mission end (all markers reported / lab end time): the conductor's RECALL begins."""
        if self.conductor is not None:
            self.clock.end(now)


class SwapGcs(SortieGcs):

    def __init__(self, stack, plan, cfg, clock, log, params, schedule, wait_for_start=False, cameras=True,
                 team_log=None, all_drones=()):
        super().__init__(stack, plan, cfg, clock, log, params, wait_for_start=wait_for_start, cameras=cameras,
                         team_log=team_log)
        self.schedule = schedule
        self.drones = list(dict.fromkeys(list(plan.launch_order) + list(all_drones)))
        self.spares = []                                 # (T7r2's failure-spare logic is not used)
        self.lanes = {i: plan.name_of("surveyor", i) for i in plan.lane_x}
        self.relays = {k: n for n, k in plan.relay_keys.items()}
        self.roster_v = 1
        self._put_roster()
        self.jobs = [dict(j.row(), status="planned") for j in schedule.jobs]
        self.shift = None                                # real START - planned START
        self.pad_now = {}                                # name -> pad it is parked on / booked
        for n in self.drones:
            self.pad_now[n] = tuple(plan.spawn_pads.get(n) or plan.pads.get(n) or (0.0, 0.0))
        self.handovers = []                              # [(num, t)]
        self.sc = SwapCfg(cfg, params)
        self.degrades = []                               # Review 1 item 3b: [(num, kind, pos, t)]
        self.real_takeoff = {}                           # T9-52: name -> when we saw it take off
        self._prev_state = {}
        self._end = None                                 # D63: the end decision (made once at the RECALL)
        # D67: the live planner (on when the plan carries its reference: swaps.live.enabled)
        self.live = None
        ref = getattr(schedule, "reference", None)
        if ref is not None:
            from mission.live_plan import LivePlanner
            self.live = LivePlanner(ref, cfg, params, log, node=self.name)
        # T10 (D70): mission.mode conductor - the hook is set by run.py (set_conductor); None in the T9 modes
        self.cond = None

    # ----- T10: the conductor (mission.mode conductor) ----------------------------------------------
    def set_conductor(self, params, manifest):
        """mission.mode conductor: from START on the conductor decides every flight (ConductorHook)."""
        self.cond = ConductorHook(self, self.cfg, params, manifest)

    def send_track(self, name, msg, now):
        """One TRACK to one drone. Dev 2's radio path (unicast with ACK, mission/messages.py) when
        the stack has it; until then a COMMAND flood carrying the same fields."""
        payload = {"cmd": "TRACK", "to": name, "seq": msg["seq"], "t_start": msg["t_start"], "dt": msg["dt"],
                   "points": [[round(float(v), 1) for v in p] for p in msg["points"]],
                   "arm": bool(msg["arm"]), "land_k": msg["land_k"], "work": bool(msg.get("work"))}
        if hasattr(self.stack, "send_track"):
            self.stack.send_track(name, payload)
        else:
            size = self.cfg["radio"]["size_bytes"]
            self.stack.flood("COMMAND", payload, size.get("TRACK", size["COMMAND"]))

    def _has_start(self, n):
        """In conductor mode every formation drone (not only the relays) shows it has STARTed by
        the "started" flag in its heartbeat: its state is "flying" from its first TRACK on, which
        now comes before START (Review 3 item 3c)."""
        if self.cond is None:
            return super()._has_start(n)
        e = self.table.get(n)
        return e is not None and (e.state == "sweeping" or bool(e.extra.get("started")))

    def conductor_begin(self, now):
        """T10 Review 3 item 3c: the conductor starts when START is DECIDED (start_lead_s before
        START itself), not at the first sweep step: its first TRACKs used to arrive 4-5 s after
        START and every lane started late (Dev 2's finding). Before START the TRACKs say "stay on
        your place"; they leave it at START. If START is postponed (Decision 69) the conductor is
        built again for the new START."""
        t0 = float(self.t0s.get(1, now))
        if self.cond.conductor is None or abs(getattr(self.cond, "t0", t0) - t0) > 1e-6:
            takeoff = {n: t for n, t in self.real_takeoff.items()}
            self.cond.begin(now, t0, takeoff)

    def conductor_sweep(self, now):
        """phase_sweep in conductor mode: no T9 swap rule runs (no JOB / HANDOVER / PACE / HOLD)."""
        self.conductor_begin(now)
        if len(self.reports) >= self.plan.roi_count:
            self.cond.end(now)
            return self.end_mission(now, "all_markers_reported")
        if not self.cameras and now >= self.lab_end:
            self.cond.end(now)
            return self.end_mission(now, "lab_end_time")
        c = self.cond.conductor
        if c is not None and self.cond.clock.tau(now) >= c.t_end:
            # T12-63 (inf_cam7): with cameras and fewer than all markers, the conductor recalled the
            # fleet at its planned end but the GCS stayed in "sweep": every drone was down at 2,254 s
            # and the run sat idle to its time limit. The planned end is a mission end like the others.
            return self.end_mission(now, "plan_end")
        self.cond.cycle(now)

    def conductor_recall(self, now):
        """phase_recall in conductor mode: the conductor's own RECALL and DESCENT grants bring
        everyone home (design 4.4); nothing of D63's end regime runs."""
        self.cond.end(now)
        if self.cond.cycle(now):
            self.after_landing(now)

    # ----- the roster -----------------------------------------------------------------------------
    def _put_roster(self):
        self.extra["roster"] = [self.roster_v, {str(k): v for k, v in self.lanes.items()},
                                {str(k): v for k, v in self.relays.items()}]

    def _roster_changed(self, now, why):
        self.roster_v += 1
        self._put_roster()
        self.log.event(now, "roster_set", node=self.name, v=self.roster_v, why=why, lanes=self.lanes,
                       relays={str(k): v for k, v in self.relays.items()})

    def holder(self, kind, pos):
        return self.lanes.get(pos) if kind == "surveyor" else self.relays.get(pos)

    # ----- one sortie, no battery-limit end ---------------------------------------------------------
    def sweep_end_t(self):
        return math.inf

    def phase_sweep(self, now):
        if self.cond is not None:
            return self.conductor_sweep(now)
        self.update_shift(now)
        if len(self.reports) >= self.plan.roi_count:
            return self.end_mission(now, "all_markers_reported")
        if not self.cameras and now >= self.lab_end:
            return self.end_mission(now, "lab_end_time")
        self.manage_swaps(now)
        self.manage_relays(now)
        self.live_cycle(now)

    # ----- D67 (T9 Review 12): the live planner ---------------------------------------------------
    def live_cycle(self, now):
        """Every cycle_s: lag of every drone in transit against the designed plan, PACE (speed
        catch-up) where it is safe, D69's HOLDs at the pads (mission/live_plan.py). Only during the
        sweep, before the end."""
        if self.live is None or self.shift is None or self._end is not None:
            return
        holders = {("surveyor", k): v for k, v in self.lanes.items()}
        holders.update({("relay", k): v for k, v in self.relays.items()})
        for n, p in self.live.cycle(now, self.shift, self.jobs, self.table, self.st, self.lost, holders):
            self.command((p["cmd"], n, p["seq"]), p, now)          # (PACE, or D69's HOLD)

    def update_shift(self, now):
        """How much later than planned everything happens: from the formation's real first
        take-off until START is chosen, then from the real START (jobs already sent are sent
        again with the corrected times)."""
        t0 = self.t0s.get(1)
        if t0 is not None:
            sh = t0 - self.schedule.t0
            if self.shift is None or abs(sh - self.shift) > 1e-6:
                self.log.event(now, "schedule_shift", node=self.name, shift_s=round(sh, 2), from_start=True)
                self.shift, self._shift_final = sh, True
        elif self.first_takeoffs.get(1) is not None and self.shift is None:
            planned_first = min(self.schedule.takeoff.values()) if getattr(self.schedule, "takeoff", None) else 0.0
            self.shift = self.first_takeoffs[1] - planned_first
            self.log.event(now, "schedule_shift", node=self.name, shift_s=round(self.shift, 2), from_start=False)
        elif self.shift is not None and not getattr(self, "_shift_final", False) and self.sc.shift_from_takeoffs:
            # T9-85: before START the estimate follows the formation's REAL take-offs. Dry batches
            # b004/b005: every take-off slot took ~4.5 s longer than the plan's model, so START came
            # 49-65 s later than the first take-off said, and the jobs sent before START (their spares
            # took off ~55 s early) flew off the plan (spare 14 waited for the last formation drone;
            # spare 23 hovered 54 s extra at the V's narrow end).
            # (both ways: an early extrapolation from one slot is noisy; every later take-off corrects
            # it, and the plan's first job leaves >= after_launch_s after the last take-off, when the
            # estimate is the last take-off's real lateness)
            est = self.launch_shift_estimate()
            if est is not None and abs(est - self.shift) > 1.0:
                self.shift = est
                self.log.event(now, "schedule_shift", node=self.name, shift_s=round(self.shift, 2), from_start=False,
                               from_takeoffs=True)

    def launch_shift_estimate(self):
        """T9-85: START shift predicted from the formation take-offs seen so far: the latest one's
        lateness against the plan, plus the same stretch (late seconds per planned second) for
        the take-offs still to come. None when nothing useful is known yet."""
        planned = getattr(self.schedule, "takeoff", None) or {}
        seen = sorted((planned[n], t) for n, t in self.real_takeoff.items() if n in planned)
        if not seen:
            return None
        p1, r1 = seen[0]
        pl, rl = seen[-1]
        est = rl - pl
        p_max = max(planned.values())
        if self.sc.shift_extrapolate and pl > p1 and p_max > pl:
            est += (est - (r1 - p1)) / (pl - p1) * (p_max - pl)
        return est

    def phase_launch(self, now):
        if self.cond is not None and self.cfg["conductor"].get("launch_by_conductor", False):
            # T12-36: the conductor launches the line itself. No launch grants, no forming up, no
            # START to wait for: the line's sweep begins start_lead_s from now and every place is
            # filled by one of the conductor's own checked lifts (conductor/core.py, jobs.plan_vacant).
            self.t0 = now + self.mcfg.get("start_lead_s", self.START_DELAY_S)
            self.t0s[self.k] = self.t0
            self.sched = LineSchedule(self.plan.x_near, self.plan.y_turn, *self.plan.route_args)
            self.log.event(now, "conductor_launch", node=self.name, t0=round(self.t0, 1))
            self.phase = "sweep"
            return
        super().phase_launch(now)
        self.update_shift(now)
        self.manage_swaps(now)

    def phase_form(self, now):
        """T7r2's "form" with T9-67: the line may START once whoever holds each lane and relay
        place NOW is on station (T7r2 checked the original formation by name: smoke run 4, relay
        1's first drone was relieved before START and START never came)."""
        holders = [n for n in list(self.lanes.values()) + list(self.relays.values()) if n]
        if holders and all(self.st(n) == "on_station" for n in self.alive(holders)):
            self.t0 = now + self.mcfg.get("start_lead_s", self.START_DELAY_S)
            self.t0s[self.k] = self.t0
            self.sched = LineSchedule(self.plan.x_near, self.plan.y_turn, *self.plan.route_args)
            self.phase = "start"
        self.update_shift(now)
        self.manage_swaps(now)

    def phase_start(self, now):
        super().phase_start(now)
        self.update_shift(now)
        self.manage_swaps(now)
        if self.cond is not None and self.k == 1:
            self.conductor_begin(now)                    # (Review 3 item 3c; again if START was postponed)
            self.cond.cycle(now)

    def manage_relays(self, now):
        """D50 with in-flight swaps: a lost relay is not replaced by the T7r2 spare (the rotation
        jobs refill relay places); with two lost the turn rows come in (T7r2 pull_in)."""
        lost_relays = [n for n in self.lost if n in self.relays.values()]
        live = self.plan.n_relays - len(lost_relays)
        if live <= self.plan.n_relays - 2:
            self.pull_in(now, live)

    # ----- the swaps -----------------------------------------------------------------------------
    def _ready_spares(self):
        busy = {j["spare"] for j in self.jobs if j["status"] in ("sent", "in_place", "handed")}
        return [n for n in self.drones if n not in self.lost and self.st(n) in ("ready", "ground")
                and n not in busy and n not in self.lanes.values() and n not in self.relays.values()]

    def track_takeoffs(self, now):
        """T9-52: every drone's REAL take-off time, from its heartbeat state (for the hard times)."""
        for n in self.drones:
            s = self.st(n)
            if s == "taking_off" and self._prev_state.get(n) != "taking_off":
                self.real_takeoff[n] = now
            self._prev_state[n] = s

    def manage_swaps(self, now):
        self.track_takeoffs(now)
        if self.shift is None:
            return
        sh = self.shift
        for j in self.jobs:
            st = j["status"]
            if st == "planned" and self.holder(j["kind"], j["pos"]) is None:
                j["status"] = "dropped"                  # (its position was given up, item 3b)
                self.log.event(now, "job_dropped", node=self.name, num=j["num"], job_kind=j["kind"], pos=j["pos"])
                continue
            # T9-170 (b023 s2: spare 16, riding out, was LOST after 10 s out of contact and FOUND 0.2 s later;
            # the job had already gone to drone 12, which took off 126 s late, and both flew to lane 3 -
            # a 17 m separation breach and the lane's gap): the job goes to another spare only once its
            # spare has stayed lost for job_lost_grace_s
            in_grace = st == "sent" and j["spare"] in self.lost and not j.get("handover") and \
                now - self.lost[j["spare"]] < self.sc.job_lost_grace_s
            if in_grace and not j.get("lost_wait_logged"):
                j["lost_wait_logged"] = True
                self.log.event(now, "job_spare_lost_wait", node=self.name, num=j["num"], spare=j["spare"],
                               grace_s=self.sc.job_lost_grace_s)
            if st == "sent" and j["spare"] in self.lost and not j.get("handover") and not in_grace:
                # its spare was lost on the way out: back to "planned" - the next ready spare takes
                # the job (job_repair below), or the position degrades at its hard time (item 3b)
                j["status"] = st = "planned"
                self.log.event(now, "job_spare_lost", node=self.name, num=j["num"], spare=j["spare"])
                if j.get("in_roster"):
                    self.relays.pop(j["pos"] + 0.5, None)
                    j["in_roster"] = None
                    self._roster_changed(now, f"job {j['num']}: spare {j['spare']} lost")
            if st == "sent" and j["spare"] not in self.lost and now >= self.hard_leave_t(j) and \
                    self.holder(j["kind"], j["pos"]) is not None:
                # T9-51: the spare is on its way but late, and the drone it relieves has reached
                # its hard time (battery: 0.9 x T_MAX): hand over NOW - the tired drone goes home,
                # the spare takes the duty as soon as it is in place (a short gap in the lane, or 3
                # relays for a moment, D50). Dry run 41: an 83 s late spare took a drone 66 s past
                # the cap.
                self.log.event(now, "early_handover", node=self.name, num=j["num"], spare=j["spare"],
                               spare_state=self.st(j["spare"]), hard_leave_t=round(self.hard_leave_t(j), 1))
                self._hand_over(j, now)
                continue
            if st in ("planned", "sent") and (st == "planned" or j["spare"] in self.lost) and \
                    now >= self.hard_leave_t(j):
                self.degrade(j, now)
                continue
            if st == "planned" and now >= j["launch_t"] + sh + j.get("retime", 0.0):
                if j["kind"] == "relay" and not self.sc.relay_beside and \
                        any(o is not j and o["kind"] == "relay" and o["status"] in ("sent", "handed")
                                                and not o.get("renamed") for o in self.jobs):
                    # decision T9-20: one relay spare in the air at a time; the next one waits
                    # PARKED on its pad (dry runs 4 and 5: a relay spare waiting at 45 m over the
                    # chain or the gate held a neighbouring relay's climb-out for 6-20 s)
                    if not j.get("held_logged"):
                        j["held_logged"] = True
                        self.log.event(now, "job_held", node=self.name, num=j["num"], why="another relay job in the air")
                    continue
                sp = j["spare"]
                ready = self._ready_spares()
                if sp not in ready and sp not in self.lost and self.retime_ok(j):
                    # Review 2 item 2: our planned spare is late (its own last job ran late): the
                    # job waits for it, moved back by whole passes (the line's geometry repeats,
                    # mirrored), as long as the drone it relieves still lands within its battery
                    # limit - instead of a different spare from another pad, which the plan never
                    # checked. Relay jobs flip their side on an odd number of passes (mirror).
                    j["retime"] = j.get("retime", 0.0) + self.pass_s
                    self.log.event(now, "job_retime", node=self.name, num=j["num"], spare=sp, why=self.st(sp),
                                   retime_s=round(j["retime"], 1))
                    continue
                if sp not in ready:
                    if not ready:
                        continue                       # nobody yet: try again next tick (logged once)
                    new = ready[0]
                    self.log.event(now, "job_repair", node=self.name, num=j["num"], planned=sp, spare=new,
                                   why=self.st(sp))
                    j["spare"] = sp = new
                j["status"] = "sent"
                j["sent_t"] = now
                self.log.event(now, "job_sent", node=self.name, num=j["num"], spare=sp, job_kind=j["kind"], pos=j["pos"])
                if self.team is not None:
                    self.team.note(now, f"JOB {j['num']}: {sp} takes off to relieve {j['kind']} {j['pos']}")
            if j["status"] == "sent":
                self.command(("JOB", j["num"]), self._job_payload(j), now)
                if j["kind"] == "relay" and not j.get("in_roster") and not self.sc.relay_beside and \
                        self.st(j["spare"]) in ("joining", "on_station", "in_place"):
                    # the relay spare counts for the others from the moment it joins (not while it
                    # flies out: before START every relay on the roster counts, T7r2)
                    self.relays[j["pos"] + 0.5] = j["spare"]
                    j["in_roster"] = now
                    self._roster_changed(now, f"job {j['num']}: {j['spare']} joins as relay {j['pos'] + 0.5}")
                if j["kind"] == "relay" and j.get("in_roster") and self.st(j["spare"]) in ("outbound", "job_out"):
                    # decision T9-18: the spare backed off (5 relays no longer fit): off the roster
                    # until it joins again in the next window
                    self.relays.pop(j["pos"] + 0.5, None)
                    j["in_roster"] = None
                    self._roster_changed(now, f"job {j['num']}: {j['spare']} backs off, rejoins later")
                if self.st(j["spare"]) == "in_place" and now >= j["handover_t"] + sh + j.get("retime", 0.0) - 1.0 \
                        and 1 in self.t0s:
                    # (T9-67: never before START is chosen - a formation surveyor waiting for START
                    # does not act on a HANDOVER, and the line's START waits for the holders)
                    self._hand_over(j, now)
            if j["status"] == "handed":
                self.command(("HANDOVER", j["num"]), j["handover"], now)
                tired = j["handover"]["frm"]
                if j.get("degraded"):
                    self._degraded_step(j, tired, now)
                    continue
                if j["kind"] == "relay" and not j.get("renamed") and \
                        (self.st(tired) not in RELAY_PLACE_STATES or tired in self.lost):
                    # the old relay is above relay_leave_z_m (the others no longer count it): the
                    # spare (pos + 0.5) becomes relay pos - the ranks do not change
                    self.relays.pop(j["pos"] + 0.5, None)
                    self.relays[j["pos"]] = j["spare"]
                    j["renamed"] = now
                    self._roster_changed(now, f"relay {j['pos']}: {tired} climbed out, {j['spare']} is relay {j['pos']}")
                if (self.st(tired) in HOME_STATES + GROUND or tired in self.lost) and (j["kind"] == "surveyor" or
                                                                                    j.get("renamed")) and \
                        self.st(j["spare"]) in ("sweeping", "on_station", "stopping", "waiting_home"):
                    j["status"] = "done"

    @property
    def pass_s(self):
        tl = self.plan.sorties.get("timeline") or {}
        return float(tl.get("pass_s", 53.0))

    def retime_ok(self, j):
        """Review 2 item 2: may job j move back one more pass? Only if its handover then still
        comes retime_margin_s before the hard time of the drone it relieves (battery)."""
        h = j["handover_t"] + self.shift + j.get("retime", 0.0) + self.pass_s
        return h <= self.hard_leave_t(j) - self.sc.retime_margin_s

    # ----- Review 1 item 3b: degrade instead of running a battery past 0.9 x T_MAX --------------
    def hard_leave_t(self, j):
        """The latest moment the drone working at j's position can leave and still land within
        the cap (0.9 x T_MAX): its take-off + cap - its planned real trip home - degrade_margin_s
        (planned times moved by the schedule shift)."""
        if getattr(self.sc, "degrade_in_turn", True) and earlier_pending(getattr(self, "jobs", ()), j):
            # T9-126 (plain bug, b012: all 12 runs): an earlier job for the same position is not
            # handed over yet, so the drone there NOW is not the one j relieves - its battery clock
            # is not j's. Job 26 (lane 8, relieves drone 4) degraded drone 3 at ~1,300 s while job
            # 13 (4 relieving 3) was on its way: lane 8 empty for 41-44 s in every run.
            return math.inf
        trip = j["land_t"] - j["handover_t"]
        holder = self.holder(j["kind"], j["pos"])
        if getattr(self.sc, "degrade_holder_on_ground", False) and holder is not None and self.st(holder) in GROUND:
            # T9-190 (plain bug, b030 s5): an early handover (T9-51) made spare 10 lane 7's holder while it
            # was still on its pad; its REAL take-off was then its FIRST sortie's (~1,200 s before), so
            # job 26 found its battery spent and degraded the lane at once: 10 took lane 7 and left it
            # in the same second, and the pad it was sent home to was booked again for another drone.
            # On the ground its battery clock has not started.
            return math.inf
        off = self.real_takeoff.get(holder)          # (T9-52: the holder's REAL take-off time)
        if off is None:
            off = j["tired_takeoff_t"] + self.shift
        return off + self.sc.cap_s - trip - self.sc.degrade_margin_s

    def degrade(self, j, now):
        """No spare can relieve j's position in time (none ready, or its spare was lost): the
        drone there goes home NOW (battery is a hard limit, a missed lane is not). A surveyor
        lane: the lanes east of it close up by one (as in T7r2), the east-most lane is left
        uncovered, and the later jobs follow their drones (a job for lane i > pos becomes a job
        for lane i - 1; jobs for the given-up chain are dropped). A relay: its key leaves the
        roster and the chain re-spaces to 3 (D50). The freed drone lands, swaps its battery and
        joins the spare pool."""
        kind, pos = j["kind"], j["pos"]
        tired = self.holder(kind, pos)
        later = [o for o in self.jobs if o is not j and o["status"] == "planned" and o["kind"] == kind]
        if kind == "surveyor":
            keys = sorted(self.lanes)
            east = [self.lanes[k] for k in keys if k > pos]
            for i, k in enumerate(k for k in keys if k >= pos):
                self.lanes[k] = east[i] if i < len(east) else None
            for o in later:
                if o["pos"] == pos:
                    o["status"] = "dropped"
                elif o["pos"] > pos:
                    o["pos"] -= 1
        else:
            # T9-104 (was T9-100): the key leaves the roster only when the old relay has climbed
            # out (manage_swaps, as for a normal relay handover) - not at once, or its neighbours
            # re-space into the place while it is still climbing out of it (b009 s1/s3, 17.2 m).
            # Nobody there (tired is None): drop the key at once.
            if tired is None:
                self.relays.pop(pos, None)
            else:
                j["pop_key"] = True
            for o in later:
                if o["pos"] == pos:
                    o["status"] = "dropped"
        j["degraded"] = now
        self.degrades.append((j["num"], kind, pos, round(now, 1)))
        self.log.event(now, "degrade", node=self.name, num=j["num"], job_kind=kind, pos=pos, frm=tired,
                       why="spare lost" if j["spare"] in self.lost else "no spare ready",
                       hard_leave_t=round(self.hard_leave_t(j), 1),
                       dropped=[o["num"] for o in later if o["status"] == "dropped"])
        if self.team is not None:
            self.team.note(now, f"DEGRADE {j['num']}: {kind} {pos} given up, {tired} goes home (battery limit)")
        if tired is None:
            j["status"] = "dropped"
            self._roster_changed(now, f"degrade {j['num']}: {kind} {pos} given up")
            return
        pad = self._landing_pad(j, tired)
        j["handover"] = {"cmd": "HANDOVER", "num": j["num"], "job_kind": kind, "pos": pos, "frm": tired,
                         "to": None, "land_pad": list(pad), "degrade": True}
        j["status"] = "handed"
        j["handed_t"] = now
        self.pad_now[tired] = tuple(pad)
        self._roster_changed(now, f"degrade {j['num']}: {kind} {pos} given up, {tired} goes home")

    def _degraded_step(self, j, tired, now):
        """One GCS tick for a given-up (degraded) job whose drone is on its way home."""
        if j.get("pop_key") and (self.st(tired) not in RELAY_PLACE_STATES or tired in self.lost):
            # T9-104: the given-up relay has climbed out (or is lost): only now does its key
            # leave the roster, and the chain re-spaces to 3 (D50)
            if self.relays.get(j["pos"]) == tired:
                self.relays.pop(j["pos"], None)
            j["pop_key"] = None
            self._roster_changed(now, f"degrade {j['num']}: relay {j['pos']} {tired} climbed out, key dropped")
        if not j.get("pop_key") and (self.st(tired) in HOME_STATES + GROUND or tired in self.lost):
            j["status"] = "done"

    def _job_payload(self, j):
        sh = self.shift
        sched = getattr(self, "sched", None)
        go = self.turns.get("go") if self.turns else None
        t0 = self.t0s.get(1, self.schedule.t0 + sh)
        rt = j.get("retime", 0.0)                        # Review 2 item 2 (whole passes)
        odd = int(round(rt / self.pass_s)) % 2 == 1 if rt else False
        side = j.get("side_m", 0.0) * (-1.0 if odd and j["kind"] == "relay" else 1.0)
        return {"cmd": "JOB", "num": j["num"], "to": j["spare"], "job_kind": j["kind"], "pos": j["pos"],
                "side_m": side, "side_deg": j.get("side_deg", 0.0),    # (T9-73)
                "delay_s": j.get("delay_s", 0.0), "t0": t0,
                "t0_final": 1 in self.t0s,
                "down_t": j["down_t"] + sh + rt, "handover_t": j["handover_t"] + sh + rt,
                "launch_t": j["launch_t"] + sh + rt,                   # (T9-88: leave on the plan's clock)
                "ride_t": (j["ride_t"] + sh + rt) if j.get("ride_t") else None,   # (T9-111)
                "lock_dx_m": float(j.get("lock_dx_m") or 0.0),                    # (T9-166)
                "wait_back_m": float(j.get("wait_back_m") or 0.0),                # (T9-168)
                "speeds": {str(k): v for k, v in (sched.speeds.items() if sched is not None else [])},
                "turns_go": go}

    def _hand_over(self, j, now):
        kind, pos = j["kind"], j["pos"]
        tired = self.holder(kind, pos)
        pad = self._landing_pad(j, tired)
        j["handover"] = {"cmd": "HANDOVER", "num": j["num"], "job_kind": kind, "pos": pos, "frm": tired,
                         "to": j["spare"], "land_pad": list(pad)}
        j["status"] = "handed"
        j["handed_t"] = now
        if kind == "surveyor":
            self.lanes[pos] = j["spare"]
            self._roster_changed(now, f"handover {j['num']}: {kind} {pos} {tired} -> {j['spare']}")
        elif self.sc.relay_beside:
            # T9 Rev 2, beside: no 5th relay - the spare is relay `pos` from the handover on (it
            # waits beside the place until the old relay has climbed, then slides in)
            self.relays[pos] = j["spare"]
            j["renamed"] = now
            self._roster_changed(now, f"handover {j['num']}: relay {pos} {tired} -> {j['spare']} (beside)")
        # (a relay: the roster changes only when the old relay has climbed out, _relay_renames)
        self.pad_now[tired] = tuple(pad)
        self.handovers.append((j["num"], now))
        self.log.event(now, "handover", node=self.name, num=j["num"], job_kind=kind, pos=pos, frm=tired, to=j["spare"],
                       planned_t=round(j["handover_t"] + self.shift + j.get("retime", 0.0), 2),
                       late_s=round(now - j["handover_t"] - self.shift - j.get("retime", 0.0), 2),
                       retime_s=j.get("retime", 0.0),
                       land_pad=list(pad))
        if self.team is not None:
            self.team.note(now, f"HANDOVER {j['num']}: {kind} {pos} from {tired} to {j['spare']}")
            self.team.comms(now, "GCS", [tired, j["spare"]], "COMMAND", j["handover"])

    def _landing_pad(self, j, tired):
        """The planned landing pad if it is free (no drone parked or booked on it), else the
        free pad nearest the forest whose column pairs with the fewest pads in use.
        D63: a swap finished after the mission end lands its tired drone on a first-wave pad
        (one the formation's trickle does not need)."""
        if getattr(self, "_end", None) is not None and self._end.get("wave_pads"):
            occ = SwapGcs._pads_heard_occupied(self)            # (T9-191)
            wp = self._end["wave_pads"]
            k = next((i for i, p in enumerate(wp) if tuple(p) not in occ), None)
            if k is not None:
                return wp.pop(k)
        # T9-180 (plain bug, b026 s9): a tired drone FLYING HOME to its pad books it too. Its job turns
        # "done" as soon as it heads home, so before it counted only while "handed": handover 22 (1,647 s)
        # gave drone 20 pad (-356, -9), where drone 15 (handover 17, 1,550 s) was still flying to; 15
        # landed first, waited there as a spare, and 20 hovered over it for 2,340 s (7 of 12 runs)
        taken = {tuple(p) for n, p in self.pad_now.items() if n != tired and n not in self.lost and
                 (self.st(n) in GROUND or self.st(n) in HOME_STATES or
                  n in [h["handover"]["frm"] for h in self.jobs if h.get("handover") and h["status"] == "handed"])}
        taken |= SwapGcs._pads_heard_occupied(self)            # (T9-191)
        # T9-194 (plain bug, b032 s7): after the mission end the formation's pads are reserved too. Handover
        # 26 (1,976 s, the two wave pads used up) gave tired drone 10 its planned pad (-362, -9) - the pad
        # the end had reserved at 1,906 s for lane 3's holder, drone 7, which then landed on top of 10
        # (1.8 m, 2,415 s; b032 s8 the same with drones 0 and 1).
        if getattr(self, "_end", None) is not None and getattr(self.sc, "end_form_pads_kept", False):
            taken |= {tuple(p) for p in (self._end.get("form_pads") or {}).values()}
        want = tuple(j["land_pad"])
        if want not in taken:
            return want
        grid = sorted({tuple(p) for p in self.pad_now.values()} | {want}, key=lambda p: (-p[0], abs(p[1])))
        for p in grid:
            if p not in taken:
                return p
        return want

    def _end_check_trickle_pads(self, now):
        """T9-194: before the formation's trickle starts, check every pad it is about to send a drone to
        (the paired pad, or - when the pads could not be paired - the drone's old pad, which nothing
        checked: b029 s11, five landers 1.8-5 m from parked drones). A pad is no good if a drone is
        heard sitting on it, if a drone outside the trickle is parked on it or flying home to it, or
        if an earlier drone of the trickle has it. Such a drone gets a free pad (nearest the forest
        first); with no free pad left it keeps what it has (the drones' own column checks still guard)."""
        tr = list(self._trickle)
        grid = sorted({tuple(p) for p in self.plan.spawn_pads.values()} | {tuple(p) for p in self.pad_now.values()},
                      key=lambda p: (-p[0], abs(p[1]), p[1]))
        taken = {tuple(p) for n, p in self.pad_now.items() if n not in tr and n not in self.lost and
                 (self.st(n) in GROUND or self.st(n) in HOME_STATES)}
        taken |= SwapGcs._pads_heard_occupied(self)
        keep, need = set(), []
        for n in tr:
            p = self.home_pad.get(n)
            p = tuple(p) if p else None
            if p is None or p in taken or p in keep:
                need.append((n, p))
            else:
                keep.add(p)
        for n, old in need:
            new = next((p for p in grid if p not in taken and p not in keep), None)
            self.log.event(now, "trickle_pad_changed", node=self.name, drone=n, was=list(old or ()),
                           pad=list(new or ()))
            if new is None:
                continue
            self.home_pad[n] = new
            self.pad_now[n] = new
            keep.add(new)

    def _pads_heard_occupied(self):
        """T9-191: the pads a drone is HEARD sitting on (last report below 1 m within 3 m of the pad's
        centre), whatever pad_now says. b030 s4: the end's wave pads included (-368, -9) while drone 18
        sat on it (landed there at 1,815 s, its booked pad); drone 6 was sent there and hovered over it
        for 2,100 s. A check on what we hear, under the bookkeeping."""
        if not getattr(getattr(self, "sc", None), "pads_heard_occupied", False):
            return set()
        grid = {tuple(p) for p in self.plan.spawn_pads.values()} | {tuple(p) for p in self.pad_now.values()}
        out = set()
        for n in self.drones:
            e = self.table.get(n)
            if e is None or e.z > 1.0:
                continue
            for p in grid:
                if math.hypot(p[0] - e.x, p[1] - e.y) <= 3.0:
                    out.add(p)
        return out

    # ----- the mission end ---------------------------------------------------------------------------
    def launched(self):
        """Airborne drones the trickle sends home (not those already on their way home)."""
        return [n for n in self.alive(self.drones) if self.st(n) not in GROUND and self.st(n) not in HOME_STATES]

    def phase_recall(self, now):
        if self.cond is not None:
            return self.conductor_recall(now)
        self.command(("RECALL", self.k), {"cmd": "RECALL", "stop_after_t": self.stop_after, "sortie": self.k}, now)
        if self.live is not None:                 # D67: no PACE after the mission end (D63's own rules)
            for n, p in self.live.stop_all(now):
                self.command((p["cmd"], n, p["seq"]), p, now)
        for j in self.jobs:                       # handovers already sent keep going out
            if j["status"] == "handed":
                self.command(("HANDOVER", j["num"]), j["handover"], now)
        if getattr(self.sc, "end_d63", False):
            return self._end_phase(now)           # T9 Review 8 / D63
        up = self.launched()
        if up and all(self.st(n) == "waiting_home" for n in up):
            self.begin_trickle(up, now)
        elif not up and all(self.st(n) in GROUND for n in self.alive(self.drones)):
            self.after_landing(now)

    def landing_order(self):
        """Spares in transit first (nearest the GCS first), then the line east to west, then the
        relays far to near."""
        gx, gy = self.plan.gcs_xyz[:2]
        working = set(self.lanes.values()) | set(self.relays.values())
        spares = [n for n in self.alive(self.drones) if n not in working and self.table.get(n) is not None]
        dist = {n: math.hypot(self.table.get(n).x - gx, self.table.get(n).y - gy) for n in spares}
        spares.sort(key=lambda n: dist[n])
        if getattr(self.sc, "trickle_far_first", False):
            # T9-130 (plain bug, dry batch b014 s6): spares 17 and 14 waited at the corridor exit,
            # 21 m apart, 14 at 137 m from the GCS (R_COMM 100 m) and heard only through 17.
            # Nearest first sent 17 home; the GRANT for 14 went out 0.3 s before 14 lost its only
            # link, never arrived, and the trickle waited for 14 for the rest of the run. Spares
            # beyond the GCS's direct reach go first, farthest first (the nearer ones keep the
            # chain for them); then those in direct reach, nearest first as before.
            reach = self.params["R_COMM"] - self.sc.trickle_far_margin_m
            far = sorted((n for n in spares if dist[n] > reach), key=lambda n: -dist[n])
            spares = far + [n for n in spares if dist[n] <= reach]
        line =[self.lanes[i] for i in sorted(self.lanes, reverse=True) if self.lanes[i] not in self.lost]
        rel = [self.relays[k] for k in sorted(self.relays, reverse=True) if self.relays[k] not in self.lost]
        return spares + line + rel

    def begin_trickle(self, up, now):
        """T7r2 trickle, every drone landing on a free pad (assigned now, pairs kept apart)."""
        super().begin_trickle(up, now)
        if self.sc.trickle_keeps_booked_pads:
            # T9-125b (plain bug, b012 s3/s4/s8/s9): a drone already on its way home has a booked
            # pad (pad_now, set at its handover); counting only drones ON the ground as "taken"
            # gave that pad to a trickle drone too (s8: 14 and 10 both on (-356, 9); s3/s4/s9:
            # a lander came down to 1.9 m of a drone parked there). Every drone outside the
            # trickle keeps its pad (on the ground, on its way home, or lost - it may still land).
            mine = set(self._trickle)
            taken = {tuple(self.pad_now[n]) for n in self.drones if n not in mine}
        else:
            taken = {tuple(self.pad_now[n]) for n in self.alive(self.drones) if self.st(n) in GROUND}
        grid = {tuple(p) for p in self.pad_now.values()}
        if getattr(self.sc, "trickle_full_grid", False):
            # T9-133 (plain bug, dry batch b015 s9): the free pads were taken from the pads in
            # pad_now only; two drones booked on one pad (or a lost drone's pad) left fewer
            # distinct pads than drones, the list ran out after a few drones, and the rest kept a
            # stale home pad: 0 and 2 both (-356, -15), 7 and 9 both (-368, -15), 17 none - 17
            # came down to 1.9 m of 2 parked on the pad it used. Every pad of the grid counts.
            grid |= {tuple(p) for p in self.plan.spawn_pads.values()}
        free = [p for p in sorted(grid, key=lambda p: (abs(p[1]) < 6, -p[0])) if p not in taken]
        for n in self._trickle:
            if free:
                self.home_pad[n] = free.pop(0)
                self.pad_now[n] = self.home_pad[n]
        self.log.event(now, "trickle_pads", node=self.name, pads={n: list(self.home_pad.get(n, ())) for n in self._trickle})

    def grant(self, what, names, now, **extra):
        if what == "home":
            extra = dict(extra, pads={n: list(self.home_pad[n]) for n in names if n in self.home_pad})
            if getattr(self, "_end", None) is not None and self._end.get("formation_t") is not None and \
                    "phase" not in extra:
                extra["phase"] = "formation"      # (D63 step 4: the drone flies T7r2's rules only)
            if getattr(self, "_end", None) is not None:
                # T9-153 (b018 s8): the order we send drones home in after the mission end is their
                # right of way at the pad gates ("home_rank" in their heartbeats). Without it a drone
                # relieved earlier in the mission still carried that old job's number and a first-time
                # flyer none: each waited at its gate for the other, to the time limit. Numbers start
                # above every job number, so a drone relieved by a finished swap (its job's number)
                # still goes before the wave, and the wave before the formation.
                ranks = self._end.setdefault("ranks", {})
                for n in names:
                    ranks.setdefault(n, END_RANK_BASE + len(ranks))
                extra["ranks"] = {n: ranks[n] for n in names}
        super().grant(what, names, now, **extra)

    def after_landing(self, now):
        """Done when the trickle is down AND every drone on its way home has landed."""
        if any(self.st(n) in SWAP_AIRBORNE for n in self.alive(self.drones)):
            return
        self.log.event(now, "sortie_landed", node=self.name, sortie=self.k)
        self.phase = "done"

    # ----- T9 Review 8 / D63: the end of the mission ---------------------------------------------
    # 1. at the RECALL, once: per swap in progress "back" (the spare goes home) or "finish" (the swap
    #    is completed beside the stopped line), by the tired drone's battery (mission/swap_end.py);
    #    a relay that cannot last goes home and the chain re-spaces to 3;
    # 2. the first wave: every drone not in the formation goes home, one at a time (T7r2's gap),
    #    the drone furthest from us in radio terms first among those that are nobody's only link,
    #    on pads the formation does not need;
    # 3. once the first wave is clear of the corridor (landed, or low over its pad): the
    #    formation's trickle exactly as the T7r2/T8 mission ends (order, gap, pads in pairs).
    def holders_now(self):
        """Who holds the 13 places now (the formation of step 4; T7r2's self.formation is its launch list)."""
        return set(self.lanes.values()) | set(self.relays.values())

    def formation_order(self):
        """T7r2's landing order on the places: the line east to west, then the relays far to
        near; a relay that cannot last (the second one, D63) goes first among the relays."""
        line = [("surveyor", i, self.lanes[i]) for i in sorted(self.lanes, reverse=True)]
        rel = [("relay", k, self.relays[k]) for k in sorted(self.relays, reverse=True)]
        front = set((self._end or {}).get("relays_front", ()))
        rel = [r for r in rel if r[2] in front] + [r for r in rel if r[2] not in front]
        return line + rel

    def _end_land_rel(self, now):
        """{(kind, pos): s after the end when that place's drone lands in the T7r2 trickle}: the
        planner's own landing model (mission_plan.landing_model, the SwapPlanner's end_need)."""
        from mission.mission_plan import landing_model
        plan = self.plan
        try:
            land = landing_model(plan, self.cfg, self.params, plan.trickle_order,
                                 lambda n: plan.pad_for(n, 2), self.pass_s)
            L = land(now)
            return {tuple(plan.roles[n]): t - now for n, t in L.items() if n in plan.roles}
        except Exception as exc:                  # (never stop the GCS over a model: worst case)
            self.log.event(now, "end_model_error", node=self.name, error=repr(exc))
            return {tuple(plan.roles[x]): (i + 1) * self.mcfg["recall_gap_s"] + 180.0
                    for i, x in enumerate(plan.trickle_order) if x in plan.roles}

    def _end_decide(self, now):
        from mission.swap_end import end_decisions, pair_pads
        sc, m = self.sc, self.mcfg
        open_jobs = []
        for j in self.jobs:
            if j["status"] == "sent":
                up = j["spare"] not in self.lost and self.st(j["spare"]) not in GROUND
                open_jobs.append({"num": j["num"], "kind": j["kind"], "pos": j["pos"], "spare": j["spare"],
                                  "status": "sent", "spare_up": up, "tired": self.holder(j["kind"], j["pos"])})
            elif j["status"] == "handed":
                open_jobs.append({"num": j["num"], "kind": j["kind"], "pos": j["pos"], "spare": j["spare"],
                                  "status": "handed", "spare_up": True, "tired": j["handover"]["frm"]})
        order = self.formation_order()
        cap = self.cfg["mission"]["plan_fraction"] * self.params["T_MAX_BATTERY"] * 60.0
        d = end_decisions(now, order, open_jobs, dict(self.real_takeoff), self._end_land_rel(now), cap,
                          m["recall_gap_s"], sc.end_wave_trip_s, m["command_lag_s"], sc.end_reserve_s)
        d["t"] = now
        d["by_num"] = {r["num"]: r for r in d["jobs"]}
        d["wave_sent"], d["wave_left"], d["formation_t"] = {}, {}, None
        self._end = d
        for r in d["jobs"]:
            self.log.event(now, "end_decision", node=self.name, **{("job_kind" if k == "kind" else k): v
                                                                   for k, v in r.items()})
            if r["branch"] == "grounded":
                j = next(x for x in self.jobs if x["num"] == r["num"])
                j["status"] = "dropped"
        for h in d["relays_home"]:                # the chain re-spaces to 3 (D50) before it leaves
            key = next(k for k, v in self.relays.items() if v == h)
            d.setdefault("relay_keys", {})[h] = key
            self.relays.pop(key)
            self._roster_changed(now, f"end: relay {key} ({h}) cannot last, home in the first wave")
        for kind, pos, h, left, need in d["short"]:
            self.log.event(now, "end_battery_short", node=self.name, job_kind=kind, pos=pos, drone=h,
                           left_s=left, need_s=need)
        # pads: the formation's first (in pairs, by place), the rest for the first wave
        on_ground = {tuple(self.pad_now[n]) for n in self.drones if self.st(n) in GROUND and n in self.pad_now}
        booked = {tuple(self.pad_now[n]) for n in self.drones if self.st(n) in HOME_STATES and n in self.pad_now}
        grid = {tuple(p) for p in self.plan.spawn_pads.values()} | {tuple(p) for p in self.pad_now.values()}
        occ = SwapGcs._pads_heard_occupied(self)               # (T9-191)
        free = sorted(grid - on_ground - booked - occ, key=lambda p: (-p[0], p[1]))
        places = [(k, p) for k, p, _h in self.formation_order()]
        got = pair_pads(places, free, self.plan.pad_sep_m, grid=sorted(grid))
        if got is None:
            d["form_pads"], paired = {}, False
        else:
            d["form_pads"], paired = got
        used = set(d["form_pads"].values())
        d["wave_pads"] = [p for p in free if p not in used]
        self.log.event(now, "end_summary", node=self.name, wave=d["wave"], relays_home=d["relays_home"],
                       relays_front=d["relays_front"], wave_s=d["wave_s"], short=len(d["short"]),
                       branches={b: sum(r["branch"] == b for r in d["jobs"])
                                 for b in ("back", "finish", "handed", "grounded")},
                       form_pads_paired=paired, free_pads=len(free), wave_pads=len(d["wave_pads"]),
                       wave_pad_list=[list(p) for p in d["wave_pads"]], on_ground=sorted(list(p) for p in on_ground),
                       booked=sorted(list(p) for p in booked), heard_occupied=sorted(list(p) for p in occ))
        if self.team is not None:
            self.team.note(now, "END: " + ", ".join(f"job {r['num']} {r['kind']} {r['pos']}: {r['branch']}"
                                                  for r in d["jobs"]) or "END: no swap in progress")

    def _end_phase(self, now):
        sc = self.sc
        if self._end is None:
            self._end_decide(now)
        d = self._end
        for r in d["jobs"]:
            if r["branch"] in ("back", "finish"):
                self.command(("END", r["num"], r["branch"]), {"cmd": "END", "num": r["num"], "to": r["spare"],
                                                              "branch": r["branch"]}, now)
        # finish: hand over once the spare is in place beside the stopped worker
        for j in self.jobs:
            r = d["by_num"].get(j["num"])
            if r is None or r["branch"] != "finish" or j["status"] != "sent":
                continue
            if now - d["t"] > sc.end_finish_timeout_s:
                # (only the time limit gives a finish up: a spare out of our radio range for a while
                # is still flying its finish and cannot hear us - e004 s1: given up as "lost", the
                # spares reached their place and waited there for the rest of the first wave)
                r["branch"] = "back"                # (the tired drone stays; logged; the END goes out again)
                self.log.event(now, "end_finish_failed", node=self.name, num=j["num"], spare=j["spare"],
                               why="timeout", lost=j["spare"] in self.lost, spare_state=self.st(j["spare"]))
                continue
            if self.st(j["spare"]) == "in_place" and j["spare"] not in self.lost and self._end_wave_slot(now):
                # (one relieved drone at a time into the first wave, T7r2's gap: e004 s3 three handed
                # over within 17 s converged on the corridor mouth)
                self._hand_over(j, now)
                d["wave_sent"][j["handover"]["frm"]] = now
                d.setdefault("wave_relieved", set()).add(j["handover"]["frm"])   # (its HANDOVER is its go home)
                d["wave_last"] = j["handover"]["frm"]
                self.log.event(now, "end_finish_handover", node=self.name, num=j["num"],
                               after_s=round(now - d["t"], 1))
        if d["formation_t"] is None:
            self._end_wave(now)
            if self._end_wave_done(now):
                self._end_formation(now)            # (then phase "land": T7r2's phase_land)

    def _end_wave(self, now):
        """Step 3: send the first wave home, one at a time."""
        from mission.swap_end import wave_order
        sc, d, m = self.sc, self._end, self.mcfg
        form = self.holders_now()
        for n in d["wave_sent"]:
            if n not in d["wave_left"] and self.st(n) not in (None, "waiting_home"):
                d["wave_left"][n] = now
                self.log.event(now, "end_wave_left", node=self.name, drone=n)
            if self.st(n) == "waiting_home" and n not in d.get("wave_relieved", ()):
                # (e005: a drone relieved by a finished swap still said "waiting_home" for a moment and
                # got a GO HOME with its old pad - a parked drone was on it; it waited over it to the end)
                self.grant("home", [n], now, phase="wave")
        if not self._end_wave_slot(now):
            return
        # (a drone whose place was just handed over goes home by itself - in-mission homing - and
        # may still say "waiting_home" for a moment: never also in the wave's queue; e003 s1/s4)
        # T9-152 (b018, 11 of 12 runs): only a handover of the drone's CURRENT flight counts. A drone
        # relieved earlier in the mission, back in the air as a holder since (s8: relay 3's drone 13,
        # relieved as a surveyor at 1,079 s), was "relieved" for ever: never sent home in the first
        # wave, which then ran into its 900 s time-out with the formation's batteries running down.
        relieved = {j["handover"]["frm"] for j in self.jobs if j.get("handover") and j["status"] in ("handed", "done")
                    and j.get("handed_t", now) >= self.real_takeoff.get(j["handover"]["frm"], -1e9)}
        cands = [n for n in self.alive(self.drones) if n not in form and n not in d["wave_sent"]
                 and n not in relieved and self.st(n) == "waiting_home"]
        # T9-147 (e007 s2/s4: the relay left 30 s after the decision, the three others had not
        # re-spaced, the chain broke and the finishing spares at the far end were lost): a relay
        # leaves only when, from the positions we hear, every airborne drone keeps a radio path
        # WITHOUT it; if that is not so end_relay_stay_s after the decision, it stays - back on the
        # roster, first among the relays in the formation's trickle (D63's second-relay rule)
        for n in [x for x in d["relays_home"] if x not in d["wave_sent"]]:
            if now - d["t"] >= sc.end_relay_stay_s and not self._end_radio_ok_without(n):
                d["relays_home"].remove(n)
                d["relays_front"].insert(0, n)
                self.relays[d["relay_keys"][n]] = n
                self._roster_changed(now, f"end: relay {d['relay_keys'][n]} ({n}) stays (no radio path for all without it)")
                self.log.event(now, "end_relay_stays", node=self.name, drone=n)
        cands = [n for n in cands if n not in d["relays_home"] or
                 (now - d["t"] >= sc.end_relay_respace_s and self._end_radio_ok_without(n))]
        if not cands:
            return
        pos = {}
        for n in self.alive(self.drones):
            e = self.table.get(n)
            if e is not None and self.st(n) in SWAP_AIRBORNE:
                pos[n] = (e.x, e.y, e.z)
        nxt = wave_order(cands, pos, self.plan.gcs_xyz, sc.end_link_frac * self.params["R_COMM"])[0]
        low = self._end_low_near_pads(cands, d["wave_pads"]) if getattr(sc, "end_low_first", False) else []
        if low:
            # T9-183 (a deadlock; b028 s5): a spare that took off 4 s before the RECALL waited at 47 m
            # beside the pads for its turn in the wave, while the landers already sent hovered at 74 m
            # over pads 18 m from it waiting for it to clear (2,000 s). A drone heard LOW near the
            # pads goes first: it lands straight from its height on the wave pad nearest to it.
            nxt = low[0]
        if d["wave_pads"]:
            k = 0
            near = getattr(sc, "end_near_pad_m", None)
            e = self.table.get(nxt)
            if near is not None and e is not None and e.z < sc.back_alt - 1.0:
                # T9-174 (plain bug, a deadlock; b024 s1/s5/s6/s7/s8): a spare that had just taken off
                # when the mission ended was sent to the NEXT wave pad and first climbed to the home
                # layer (74 m) - into a lander hovering there over a pad nearby, which waited for it
                # to clear (s1: drone 15 at 47 m over (-356, -9), drone 23 at 74 m over (-362, 9),
                # 2,200 s, nobody landed after them). Now a drone heard LOW near the pads gets the
                # free wave pad nearest to it, and lands there from its height (_end_wave_home).
                dist = [math.hypot(p[0] - e.x, p[1] - e.y) for p in d["wave_pads"]]
                if min(dist) <= float(near):
                    k = int(min(range(len(dist)), key=lambda i: dist[i]))
            occ = SwapGcs._pads_heard_occupied(self)            # (T9-191)
            if tuple(d["wave_pads"][k]) in occ:
                k = next((i for i, p in enumerate(d["wave_pads"]) if tuple(p) not in occ), k)
            self.home_pad[nxt] = d["wave_pads"].pop(k)
            self.pad_now[nxt] = self.home_pad[nxt]
        elif getattr(sc, "end_wave_pad_fresh", False):
            p = self._end_fresh_pad(nxt, d)
            if p is not None:
                self.home_pad[nxt] = p
                self.pad_now[nxt] = p
        d["wave_sent"][nxt] = now
        d["wave_last"] = nxt
        self.grant("home", [nxt], now, phase="wave")
        self.log.event(now, "end_wave_go", node=self.name, drone=nxt, index=len(d["wave_sent"]) - 1,
                       pad=list(self.home_pad.get(nxt, ())), order=[n for n in cands])

    def _end_fresh_pad(self, n, d):
        """T9-186 (plain bug, b029 s5): the end's wave pads had run out (2, both used), so drone 0 was
        sent home with its OLD pad (-356, -15) - where drone 20, sent home there at 1,745 s, had just
        landed; 0 hovered over it for 2,000 s. Now: a pad nobody is parked on, booked for or holds
        in pad_now (and not a formation pad), nearest to the drone; None if there is none."""
        grid = {tuple(p) for p in self.plan.spawn_pads.values()} | {tuple(p) for p in self.pad_now.values()}
        taken = {tuple(p) for m, p in self.pad_now.items() if m != n}
        taken |= {tuple(p) for p in (d.get("form_pads") or {}).values()}
        taken |= SwapGcs._pads_heard_occupied(self)            # (T9-191)
        free = [p for p in grid if p not in taken]
        if not free:
            return None
        e = self.table.get(n)
        if e is None:
            return sorted(free, key=lambda p: (-p[0], p[1]))[0]
        return min(free, key=lambda p: math.hypot(p[0] - e.x, p[1] - e.y))

    def _end_low_near_pads(self, cands, pads):
        """T9-183: the candidates heard LOW (below the home layer) within end_near_pad_m of a free
        wave pad, nearest first."""
        sc = self.sc
        near = getattr(sc, "end_near_pad_m", None)
        if near is None or not pads:
            return []
        out = []
        for n in cands:
            e = self.table.get(n)
            if e is None or e.z >= sc.back_alt - 1.0:
                continue
            dmin = min(math.hypot(p[0] - e.x, p[1] - e.y) for p in pads)
            if dmin <= float(near):
                out.append((dmin, n))
        return [n for _d, n in sorted(out)]

    def _end_radio_ok_without(self, n):
        """From the positions we hear: does every airborne drone except n reach us (links of at most
        end_link_frac x R_COMM) when n is taken away?"""
        from mission.swap_end import radio_hops
        pos = {}
        for m in self.alive(self.drones):
            e = self.table.get(m)
            if m != n and e is not None and self.st(m) in SWAP_AIRBORNE:
                pos[m] = (e.x, e.y, e.z)
        g = tuple(self.plan.gcs_xyz)
        hops = radio_hops((g[0], g[1], g[2] if len(g) > 2 else 0.0), pos, self.sc.end_link_frac * self.params["R_COMM"])
        return all(m in hops for m in pos)

    def _end_wave_slot(self, now):
        """May the next first-wave drone go now? Once the previous one has left its place (its
        state changed) at least T7r2's recall_gap_s ago (or it is lost)."""
        d = self._end
        last = d.get("wave_last")
        if last is None or last in self.lost:
            return True
        left = d["wave_left"].get(last)
        if left is None and self.st(last) not in (None, "waiting_home"):
            d["wave_left"][last] = left = now
        return left is not None and now - left >= self.mcfg["recall_gap_s"]

    def _clear_of_corridor(self, n):
        """Landed, on the ground, lost - or below clear_z_m over its own pad."""
        st = self.st(n)
        if n in self.lost or st in GROUND:
            return True
        e = self.table.get(n)
        pad = self.home_pad.get(n) or self.pad_now.get(n)
        return e is not None and pad is not None and e.z < self.sc.end_clear_z_m and \
            math.hypot(e.x - pad[0], e.y - pad[1]) < 5.0 and st in ("pad_approach", "landing")

    def _end_wave_done(self, now):
        d = self._end
        if any(r["branch"] == "finish" and next(j for j in self.jobs if j["num"] == r["num"])["status"] == "sent"
               for r in d["jobs"]):
            return False                           # (a finishing swap is not in place yet)
        form = self.holders_now()
        rest = [n for n in self.alive(self.drones) if n not in form]
        if all(self._clear_of_corridor(n) for n in rest):
            return True
        if now - d["t"] >= self.sc.end_wave_timeout_s:
            if not d.get("wave_timeout"):
                d["wave_timeout"] = True
                self.log.event(now, "end_wave_timeout", node=self.name,
                               stuck={n: self.st(n) for n in rest if not self._clear_of_corridor(n)})
            return True
        return False

    def _end_formation(self, now):
        """Step 4: the formation's T7r2 trickle, once every holder waits for GO HOME."""
        d = self._end
        form = self.holders_now()
        up = [n for n in self.launched() if n in form]
        if d["formation_t"] is None:
            if up and not all(self.st(n) == "waiting_home" for n in up):
                return
            d["formation_t"] = now
            self.log.event(now, "end_wave_done", node=self.name, wave_s=round(now - d["t"], 1),
                           wave=list(d["wave_sent"]))
            if not up:
                return self.after_landing(now)
            order = [h for _k, _p, h in self.formation_order() if h in up]
            self._trickle = order + [n for n in up if n not in order]
            self._trickle_i = 0
            self._sent_t, self._left_t = {}, {}
            self._trickle_wait = None
            for k, p, h in self.formation_order():
                pad = d["form_pads"].get((k, p))
                if pad is not None:
                    self.home_pad[h] = pad
                    self.pad_now[h] = pad
            if getattr(self.sc, "end_form_pads_kept", False):
                SwapGcs._end_check_trickle_pads(self, now)
            self.log.event(now, "trickle_order", node=self.name, order=self._trickle, sortie=self.k)
            self.log.event(now, "trickle_pads", node=self.name,
                           pads={n: list(self.home_pad.get(n, ())) for n in self._trickle})
            self.phase = "land"
