"""
sortie_gcs.py - the GCS agent of task T7r2 (D46-D51): the two-sortie mission.

Everything it knows about the drones comes from their heartbeats; everything it tells them is
a COMMAND flood, repeated every command_repeat_s. Commands carry the sortie number k.

Phases of one sortie k (as T6j's, plus the new ones):
  launch       GRANT launch (sortie k) to one launch group at a time; the next group goes
               once this one is at transit height and apron_clear_m from its pads (D51: a
               group = drones on pads >= 24 m apart). Sortie 1 from the kit's pads, later
               sorties from the D51 home pads, in the reverse landing order (pairs).
  form         every formation drone "on_station"
  start        START (t0 = now + 2 s) until every drone holds it
  sweep        until: all markers reported (MISSION END), or - without cameras (dry runs,
               lab) - last_marker_s + one cycle (MISSION END), or this sortie's battery
               limit (sortie end: another sortie follows), or the panel's Recall (MISSION END)
  recall       RECALL until every airborne drone waits ("waiting_home")
  land         trickle recall (T6h/T6j rules): GO HOME one at a time, east end first,
               relays last
  swap         every drone swaps its battery on its pad (swap_s), then "ready"
  wait_launch  until the next sortie's planned launch time (sortie 2: planned backwards so the
               line sweeps from about 1790 s, D49; later sorties: at once)
  done         the mission has ended and every drone is on its pad

Failures (D50): a drone heard airborne and then silent for loss_confirm_s is confirmed
LOST (logged, LOST flooded; the relays already acted after 1 s). A lost relay is replaced by
the spare only while the GCS is completely free (sweeping, no take-off, landing or swap,
and at least replace_min_s before the sweep ends). With two relays lost and no spare, the
turn rows come in (TURNS proposal; TURNS_GO once every surveyor holds it).
"""

import math
import time

from mission.agents.ground import MissionGcs
from mission.agents.sortie import AIRBORNE_STATES, stack_rest_height
from mission.chain import pull_in_turn
from mission.mission_plan import home_route, route_distance
from mission.pads import pair_groups
from mission.sweep import LineSchedule

GROUND_STATES = (None, "ground", "ready", "landed", "swapping")


class SortieGcs(MissionGcs):

    def __init__(self, stack, plan, cfg, clock, log, params, wait_for_start=False, cameras=True, team_log=None):
        super().__init__(stack, plan, cfg, clock, log, params, wait_for_start=wait_for_start)
        self.cameras = cameras
        self.team = team_log                       # LOGGING.md records (mission/team_log.py)
        self.k = 1
        self.formation = list(plan.launch_order)   # who flies the next sortie
        self.drones = list(plan.launch_order) + list(plan.spares)
        self.role_of = {n: tuple(r) for n, r in plan.roles.items()}
        self.home_pad = {n: tuple(p) for n, p in plan.home_pads.items()}
        self.spares = list(plan.spares)
        self.lost = {}                             # name -> sim time confirmed
        self.replaced = {}                         # lost relay -> replacement
        self.replacement = None                    # [spare, lost relay, key, granted at]
        self.turns_num = 0
        self.turns = None                          # current TURNS proposal {num, y}
        self.mission_over = False
        self.first_takeoffs = {}                   # sortie -> sim time
        self.sortie_times = {}                     # sortie -> {phase: sim time}
        self.t0s = {}
        tl = plan.sorties["timeline"]
        self.tl = tl
        self.launch_at = {2: tl["s2"]["launch_abs"]}
        self.lab_end = cfg["mission"]["last_marker_s"] + cfg["mission"]["lab_end_cycles"] * tl["cycle_s"]
        self.groups = [list(g) for g in plan.launch_groups]
        self._group_i = 0
        self._stack_moving = {}       # T12-C14: drone -> last time it was seen moving vertically (stack_clear)
        self.reports_meta = {}
        self.limit_rel = {}                        # sortie -> sweep limit after its first take-off
        self._next = None

    # ----- commands -----------------------------------------------------------------------
    def grant(self, what, names, now, **extra):
        payload = {"cmd": "GRANT", "what": what, "to": list(names), "sortie": self.k, **extra}
        self.command((what, tuple(names), self.k), payload, now)

    def command(self, key, payload, now):
        first = self._last_cmd.get(key) is None
        super().command(key, payload, now)
        if first and self.team is not None:
            self.team.comms(now, "GCS", payload.get("to") or "*", "COMMAND", payload)

    def phase_name(self):
        return f"s{self.k}:{self.phase}"

    # ----- who is where ------------------------------------------------------------------------
    def alive(self, names):
        return [n for n in names if n not in self.lost]

    def pad_of(self, n):
        """The pad drone n takes off from in the current sortie (GCS knowledge): sortie 1 the
        kit's pad; later its home pad; a spare launching as a replacement: its own pad."""
        if self.k == 1 or n in getattr(self, "launch_replace", {}):
            return tuple(self.plan.spawn_pads[n])
        return self.home_pad[n]

    def landing_order(self):
        inv = dict(self.replaced)
        # A replacement still in progress (the spare launched, not yet heard "on_station") also
        # takes the lost relay's place in the order. T7r2 dry run (relay 2 killed in sortie 2):
        # the spare joined 5 s before the recall, the GCS never heard it on station, put it
        # LAST, the relays nearer the GCS went home first and the spare was left 150 m out,
        # out of radio contact, never hearing its GO HOME (time limit).
        r = getattr(self, "replacement", None)
        if r is not None and r[1] not in inv:
            inv[r[1]] = r[0]
        order = [inv.get(n, n) for n in self.plan.trickle_order]
        return [n for n in order if n not in self.lost]

    def launched(self):
        return [n for n in self.alive(self.drones) if self.st(n) not in GROUND_STATES]

    def sweep_end_t(self):
        """When this sortie's sweep ends for the battery (sim s), from its first take-off."""
        t1 = self.first_takeoffs.get(self.k)
        if t1 is None:
            return math.inf
        rel = self.limit_rel.get(self.k, self.tl["s1"]["sweep_end_rel"] if self.k == 1
                                 else self.tl["s2"]["sweep_end_rel_limit"])
        return t1 + rel

    # ----- loop ------------------------------------------------------------------------------
    def run(self):
        next_list = None
        if self.team is not None:
            self.team.mission(self.clock(), "start", note="T7r2 two-sortie mission (D49)")
        while not self.stop_event.is_set():
            self.loop_count += 1
            now = self.clock()
            for msg in self.messages():
                if msg.type == "POI_REPORT":
                    self.receive_report(msg, now)
            if next_list is None or now >= next_list:
                self.stack.flood("REPORTED_LIST", {"ids": sorted(self.reports)},
                                 self.cfg["radio"]["size_bytes"]["REPORTED_LIST"])
                next_list = now + self.acfg["reported_list_period_s"]
            if self.k not in self.first_takeoffs and any(
                    self.st(n) in ("taking_off", "outbound") for n in self.alive(self.formation)):
                self.first_takeoffs[self.k] = now
                self.times.setdefault("first_takeoff", now)
                self.log.event(now, "sortie_first_takeoff", node=self.name, sortie=self.k)
            if self.first_takeoff is None and self.first_takeoffs:
                self.first_takeoff = min(self.first_takeoffs.values())
            self.watch_losses(now)
            # Decision 81: the authoritative LOST list, versioned, in our heartbeat (and passed
            # on in every drone's): a drone that missed a FOUND (sent once) or a LOST repairs its
            # list from it.
            self.extra["lost"] = [getattr(self, "lost_version", 0), sorted(self.lost)]
            # T12-30: which drones are on their pads (landed / swapping / ready), flooded on each change:
            # drones far from the pads cannot hear them and the stacked landing must not wait for them
            down = sorted(n for n in self.drones if self.st(n) in ("landed", "swapping", "ready"))
            if down != getattr(self, "_down", None):
                self._down, self._down_v = down, getattr(self, "_down_v", 0) + 1
            self.command(("DOWN", self._down_v), {"cmd": "DOWN", "v": self._down_v, "names": self._down}, now)
            if self._recall_requested and self.phase in ("wait_start", "launch", "form", "start", "sweep"):
                self.end_mission(now, self._recall_requested)
            old = self.phase
            getattr(self, "phase_" + self.phase)(now)
            for name in list(self.lost):
                self.command(("LOST", name), {"cmd": "LOST", "name": name, "v": getattr(self, "lost_version", 0)}, now)
            if self.mission_over and self.phase == "done":
                self.command("MISSION_DONE", {"cmd": "MISSION_DONE"}, now)
            if self.phase != old:
                self.times[f"s{self.k}_{self.phase}"] = now
                self.sortie_times.setdefault(self.k, {})[self.phase] = now
                self.log.event(now, "gcs_phase", node=self.name, phase=self.phase, sortie=self.k)
            if self.phase == "done":
                for _ in range(3):                         # let MISSION_DONE out
                    self.command("MISSION_DONE", {"cmd": "MISSION_DONE"}, self.clock() + 10)
                return
            time.sleep(0.05)

    # ----- mission end -------------------------------------------------------------------------
    def end_mission(self, now, why, stop_at=None):
        """Mission end (task 2.10): logged, then the recall; no further sortie."""
        if self.mission_over:
            return
        self.mission_over = True
        self.log.event(now, "mission_end", node=self.name, reason=why, phase=self.phase, sortie=self.k,
                       reports=len(self.reports))
        if self.team is not None:
            self.team.mission(now, "end", note=f"{why}; {len(self.reports)} markers reported; sortie {self.k}")
        self.begin_recall(now, why, stop_at)

    def end_sortie(self, now, why, stop_at=None):
        if self.one_sortie():                     # T12-33: the only sortie: its end is the mission's end
            return self.end_mission(now, why + "_one_sortie", stop_at=stop_at)
        self.log.event(now, "sortie_end", node=self.name, reason=why, sortie=self.k,
                       stop_at=None if stop_at is None else round(stop_at, 2))
        self.begin_recall(now, why, stop_at)

    def begin_recall(self, now, why, stop_at=None):
        self.end_reason = why
        t0 = self.t0s.get(self.k)
        self.stop_after = now + 1.0 if t0 is not None and now >= t0 - 0.5 else now
        if stop_at is not None and t0 is not None and stop_at > self.stop_after:
            self.stop_after = stop_at              # T12-5: the turn the line stops at (stop_tau)
        self.phase = "recall"

    # ----- launch -----------------------------------------------------------------------------
    def one_sortie(self):
        """T12-33: the planner chose ONE sortie (two do not fit): launched late, START aligned to the last
        marker, and the mission ends when it does."""
        return self.tl.get("mode") == "one_sortie"

    def phase_wait_start(self, now):
        if self._start_requested:
            if self.one_sortie():
                at = float(self.tl["one"]["launch_abs"])
                if now < at:                      # wait on the pads for the planned launch time
                    if not getattr(self, "_one_logged", False):
                        self._one_logged = True
                        self.log.event(now, "one_sortie_wait", node=self.name, launch_at=round(at, 1),
                                       choice=self.tl.get("choice"))
                        if self.team is not None:
                            self.team.note(now, f"PLAN: {self.tl.get('choice')}")
                    return
                self.limit_rel[1] = float(self.tl["one"]["sweep_end_rel"])
            self.phase = "launch"

    def phase_launch(self, now):
        # Decision 82: groups keep their places; a group whose drones are all lost is stepped
        # over. (Dropping it from the list shifted the index: T7r2 dry run, 30 % loss - the
        # two drones of an EARLIER group were declared lost while the current group took off,
        # and the next group was granted at once: two drones took off 6 m apart.)
        groups = [self.alive(g) for g in self.groups]
        while self._group_i < len(groups) and not groups[self._group_i]:
            self._group_i += 1
        if self._group_i >= len(groups):
            self.phase = "form"
            return
        g = groups[self._group_i]
        if any(self.st(n) in GROUND_STATES for n in g):
            rep = [n for n in g if n in getattr(self, "launch_replace", {})]
            if rep:                                   # a spare replacing a lost relay: its own grant
                for n in rep:
                    self.grant("launch", [n], now, replace=self.launch_replace[n])
                rest = [n for n in g if n not in rep]
                if rest:
                    self.grant("launch", rest, now)
            else:
                self.grant("launch", g, now)
            return
        ok = True
        if self.mcfg.get("launch_stack"):
            ok = self.stack_clear(g, groups[self._group_i + 1:])
        else:
            for n in g:
                e = self.table.get(n)
                px, py = self.pad_of(n)
                if not (e.z >= self.plan.out_alt - 2.0 and math.hypot(e.x - px, e.y - py) >= self.plan.apron_clear_m):
                    ok = False
        if ok:
            self.log.event(now, "apron_released", node=self.name, group=g, sortie=self.k)
            self._group_i += 1
            while self._group_i < len(groups) and not groups[self._group_i]:
                self._group_i += 1
            if self._group_i >= len(groups):
                self.phase = "form"

    def stack_clear(self, g, later):
        """T12-2 STACKED DEPARTURES: may the next launch group lift? Yes once every drone of group
        g has left the ground and every drone still near the GCS on its way out (taking off or
        outbound) is at least R_SAFE + launch_stack_margin_m away, in 3D, from every pad of the next
        group. The drones climb straight up first, so this takes a few seconds, not the ~40 s of
        flying to the transit height and apron_clear_m sideways. Each drone of the next group
        still checks its own take-off column before it arms (SortieMixin.take_off)."""
        nxt = next((h for h in later if h), [])
        air = self.cfg["fleet"]["airborne_above_m"]
        for n in g:
            e = self.table.get(n)
            if e is None or self.st(n) in GROUND_STATES or e.z < air:
                return False
        need = self.params["R_SAFE"] + self.mcfg.get("launch_stack_margin_m", 4.0)
        pads = [self.pad_of(m) for m in nxt]
        # the next group's autopilot take-off goes straight up to takeoff_handoff_m without our
        # safety hold: measure from there (1 km dry run, wide pads, OUT layer 26 m: released at
        # 28.6 m from the pads on the ground, 23 m once the next drones were up: both held)
        hz = float(self.mcfg.get("takeoff_handoff_m", 6.0))
        now = self.clock()
        air_now = {n: self.table.get(n) for n in self.alive(self.drones) if self.st(n) in ("taking_off", "outbound")}
        pair_m = float(self.mcfg["parallel_pad_sep_m"]) - 0.5
        clear = True
        for n, e in air_now.items():
            z = e.z
            if self.st(n) == "taking_off":
                # T12-C14: count it at the height it will REST at (its ceiling under the drones above it,
                # less an overshoot while it has not stood still), not at the top of an overshoot
                if abs(e.vz) > float(self.mcfg.get("launch_settled_mps", 0.3)):
                    self._stack_moving[n] = now
                settled = now - self._stack_moving.get(n, -1e9) >= float(self.mcfg.get("launch_settled_s", 2.0))
                ceil = self.plan.out_alt
                for k, o in air_now.items():
                    side = math.hypot(o.x - e.x, o.y - e.y)
                    if k != n and side < min(need, pair_m) and o.z > e.z + 2.0:
                        ceil = min(ceil, o.z - math.sqrt(need * need - side * side))
                climbing = e.vz > float(self.mcfg.get("launch_climbing_mps", 1.5))
                z = stack_rest_height(e.z, ceil, settled or climbing, float(self.mcfg.get("launch_overshoot_m", 4.0)))
            if any(math.dist((e.x, e.y, z), (px, py, hz)) < need for px, py in pads):
                clear = False
        return clear

    def phase_form(self, now):
        if all(self.st(n) == "on_station" for n in self.alive(self.formation)):
            self.t0 = now + self.mcfg.get("start_lead_s", self.START_DELAY_S)
            if (self.k >= 2 or self.one_sortie()) and self.mcfg.get("sortie2_align_turn") \
                    and self.tl["s2"].get("t0_target_abs"):
                self.t0 = max(self.t0, float(self.tl["s2"]["t0_target_abs"]))     # T12-6
            self.t0s[self.k] = self.t0
            self.sched = LineSchedule(self.plan.x_near, self.plan.y_turn, *self.plan.route_args)
            self.phase = "start"

    def _has_start(self, n):
        e = self.table.get(n)
        if e is None:
            return False
        if self.role_of.get(n, ("",))[0] == "relay":
            return bool(e.extra.get("started")) and e.extra.get("sortie") == self.k
        return e.state == "sweeping"

    def _has_t0(self, n):
        """n's heartbeat shows it holds THIS sortie's (latest) START time."""
        e = self.table.get(n)
        t0 = e.extra.get("t0") if e is not None else None
        return t0 is not None and e.extra.get("sortie") == self.k and abs(t0 - self.t0) < 1e-3

    def phase_start(self, now):
        """Flood START (t0 start_lead_s ahead). Decision 69: if a formation drone has not shown
        it holds t0 by start_confirm_s before t0, POSTPONE (a new, later t0 for everyone; a
        drone takes a later t0 only while it has not started). T7r2 dry run, 20 % packet loss:
        the two east surveyors heard START 53 s late - their only neighbour had already left
        with the line - and joined the sweep 229 m behind it."""
        self.command(("START", self.k, self.t0), {"cmd": "START", "t0": self.t0, "sortie": self.k}, now)
        alive = self.alive(self.formation)
        if all(self._has_start(n) for n in alive):
            self.phase = "sweep"
            return
        margin = self.mcfg.get("start_confirm_s", 0.0)
        if margin > 0 and self.t0 - margin <= now < self.t0:
            missing = [n for n in alive if not self._has_t0(n)]
            if missing:
                old = self.t0
                self.t0 = now + self.mcfg.get("start_lead_s", self.START_DELAY_S)
                self.t0s[self.k] = self.t0
                self.log.event(now, "start_postponed", node=self.name, old_t0=round(old, 3), t0=round(self.t0, 3),
                               missing=missing, sortie=self.k)
                if self.team is not None:
                    self.team.note(now, f"START postponed: {len(missing)} drone(s) had not confirmed it")
                self.command(("START", self.k, self.t0), {"cmd": "START", "t0": self.t0, "sortie": self.k}, now)

    # ----- sweep ------------------------------------------------------------------------------
    def phase_sweep(self, now):
        if len(self.reports) >= self.plan.roi_count:
            return self.end_mission(now, "all_markers_reported")
        if not self.cameras and self.mcfg.get("sortie2_align_turn") and self.t0 is not None \
                and getattr(self, "sched", None) is not None:
            # T12-6 (dry runs): the mission ends once the line has reached both turn rows after the last
            # marker appeared: recall during the pass that completes it, to stop at its end
            # (turns only: starts[0] is the line's start at y = 0, not a turn row; a sortie 2 that STARTed
            # after the last marker otherwise ended after half a pass. Dry run 7bb9fa0a.)
            b = [s for s in self.sched.starts[1:] if s >= float(self.mcfg["last_marker_s"]) - self.t0 - 1e-6]
            if len(b) >= 2 and now >= self.t0 + b[0]:
                return self.end_mission(now, "lab_end_time", stop_at=self.t0 + b[1] - 0.05)
        elif not self.cameras and now >= self.lab_end:
            return self.end_mission(now, "lab_end_time")
        if self.mcfg.get("recall_at_turn") and self.t0 is not None and getattr(self, "sched", None) is not None:
            # T12-5: the line can stop only at a turn (stop_tau). Recall now, to stop at the NEXT
            # turn, when the turn after it would come later than this sortie's sweep limit: the line
            # then always stops at a turn at or before the limit, whatever ends the sweep (battery,
            # markers, lab end), and the planner's model needs no extra pass after the limit.
            rel = now - self.t0
            nxt = [s for s in self.sched.starts if s >= rel]
            if len(nxt) >= 2 and self.t0 + nxt[1] > self.sweep_end_t():
                return self.end_sortie(now, "battery_limit", stop_at=self.t0 + nxt[0] - 0.05)
        if now >= self.sweep_end_t():
            return self.end_sortie(now, "battery_limit")
        self.manage_relays(now)

    def manage_relays(self, now):
        """D50: replace a lost relay with the spare while the GCS is free; with two lost and
        not (yet) replaced, pull the turn rows in.
        Decision 96 (T7r2 lab round 3, two relays killed): the pull-in ran only when NO spare
        was left. With a spare on its pad that could not launch (the sweep had 22 s left, under
        replace_min_s) the GCS returned early, the line kept its full width with 2 relays and a
        hop reached 112.8 m (R_COMM 100) for 6 s. Now the pull-in follows the relays actually
        on the chain, whatever the spare does."""
        lost_relays = [n for n in self.lost if self.role_of.get(n, ("",))[0] == "relay" and n not in self.replaced]
        self._replace_relays(now, lost_relays)
        live = self.plan.n_relays - len(lost_relays)
        if live <= self.plan.n_relays - 2:
            self.pull_in(now, live)

    def _replace_relays(self, now, lost_relays):
        """The spare part of manage_relays: launch it, or follow its join."""
        r = self.replacement
        if r is not None:
            spare, dead, key, _t = r
            if self.st(spare) in GROUND_STATES and spare not in self.lost:
                self.grant("launch", [spare], now, replace=self.replace_info(key, dead))
            elif self.st(spare) == "on_station":
                self.log.event(now, "relay_replaced", node=self.name, spare=spare, lost=dead, key=key,
                               after_s=round(now - self.lost[dead], 2))
                if self.team is not None:
                    self.team.note(now, f"RELAY JOINED: {spare} replaces {dead} (relay {key})")
                self.replaced[dead] = spare
                self.role_of[spare] = ("relay", key)
                self.home_pad[spare] = self.home_pad[dead]
                self.formation[self.formation.index(dead)] = spare
                self.spares.remove(spare)
                self.replacement = None
            return
        todo = [n for n in lost_relays]
        spares = [s for s in self.spares if s not in self.lost and self.st(s) in GROUND_STATES]
        if todo and spares:
            if self.sweep_end_t() - now >= self.mcfg["replace_min_s"] and self.gcs_free():
                dead = todo[0]
                key = self.role_of[dead][1]
                self.replacement = [spares[0], dead, key, now]
                self.log.event(now, "relay_replacement_launch", node=self.name, spare=spares[0], lost=dead, key=key)
                self.grant("launch", [spares[0]], now, replace=self.replace_info(key, dead))
            return

    def replace_info(self, key, dead):
        """What a spare joining mid-sweep needs: its relay key and home pad, and the sweep's
        START time and any turn-row change already applied (T7r2 dry run: without t0 the spare
        thought the line was still at rest at y = 0 and came down at the wrong place)."""
        go = self.turns.get("go") if self.turns else None
        return {"key": key, "pad": list(self.home_pad[dead]), "for": dead, "mid_sweep": True,
                "t0": self.t0, "turns_go": go}

    def gcs_free(self):
        """No take-off, landing or swap in progress at the GCS (heartbeats)."""
        busy = ("taking_off", "outbound", "pad_approach", "landing", "swapping", "at_gate")
        return not any(self.st(n) in busy for n in self.alive(self.drones))

    def pull_in(self, now, live):
        """D50 second loss: numbered TURNS proposal; TURNS_GO (from two segments ahead) once
        every surveyor's heartbeat holds it (Stage 1 3a.4: apply only with everyone)."""
        if self.turns is None or self.turns.get("live") != live:
            # (pull_in_margin_m below the hop limit: the relays fly a smoothed place that lags
            # the exact one by a little; T7r2 dry run: 95.14 m with no margin)
            y = pull_in_turn(self.plan.relay_geo, self.plan.x_near, self.plan.y_turn, live,
                             self.cfg["planner"]["hop_margin"] * self.params["R_COMM"]
                             - self.mcfg.get("pull_in_margin_m", 0.0), step_m=2.0)
            self.turns_num += 1
            self.turns = {"num": self.turns_num, "y": round(y, 2), "live": live, "go": None}
            self.log.event(now, "turns_proposed", node=self.name, num=self.turns_num, y=round(y, 2), relays=live)
        t = self.turns
        self.command(("TURNS", t["num"]), {"cmd": "TURNS", "num": t["num"], "y": t["y"]}, now)
        surveyors = [n for n in self.alive(self.formation) if self.role_of[n][0] == "surveyor"]
        if t["go"] is None and all((self.table.get(n).extra.get("turns") or 0) >= t["num"] for n in surveyors
                                   if self.table.get(n)):
            # From the NEXT segment if there are at least 5 s left of this one (every agent gets
            # TURNS_GO in time; consensus already holds), else the one after. T7r2 dry run: with
            # +2 a recall stopped the line at the old turn row, out of reach of the 2 relays.
            cur = self.sched.segment_at(now - self.t0)
            left = self.sched.starts[cur + 1] - (now - self.t0) if cur + 1 < len(self.sched.starts) else 0.0
            seg = cur + 1 if left >= 5.0 else cur + 2
            # Decision 100 (T7r2 lab round 4, two relays killed): the pass in progress ran on
            # to the old turn row, out of reach of the two relays left (hop 125 m), and the
            # recall stopped the line there for good. Cut the pass in progress at the new row
            # when the line still flies the same for the next cut_lead_s (every agent applies
            # it before anything changes).
            lead = self.mcfg.get("turns_cut_lead_s", 8.0)
            cut = self.sched.cut_keeps_ref(cur, t["y"], now - self.t0 + lead)
            if cut:
                seg = cur
            t["go"] = {"cmd": "TURNS_GO", "num": t["num"], "y": t["y"], "from_seg": seg, "sortie": self.k,
                       "cut": cut}
            self.sched.set_turn_y(seg, t["y"], cut=cut)
            self.log.event(now, "turns_go", node=self.name, **{k: v for k, v in t["go"].items() if k != "cmd"})
        if t["go"] is not None:
            self.command(("TURNS_GO", t["num"]), t["go"], now)

    # ----- losses -------------------------------------------------------------------------------
    def watch_losses(self, now):
        """D50 "confirm afterwards", with Stage 1's rule for runs of silence (§3d.1):
          * silence is measured against the newest heartbeat from anyone (a stall of the GCS's
            own reception confirms nobody);
          * along the chain (GCS - relays by key - surveyors west to east), a SINGLE silent
            member whose chain neighbours on both sides are heard is confirmed lost after
            loss_confirm_s (with the chain split by a loss at a turn, only once the survivors'
            re-spacing has healed it);
          * a longer silent run, or a silent tail (everyone beyond a point), is NOT confirmed:
            those drones are out of contact (the chain is broken next to them), not dead -
            the survivors re-space and they come back. A single silent last member is
            confirmed after 3 x loss_confirm_s;
          * a drone not on the chain (in transit) is confirmed after transit_confirm_s;
          * a "lost" drone heard again is FOUND (logged and flooded)."""
        names = [n for n in self.table.names() if n != self.name]
        # Decision 95: silence on the GCS's own clock (arrival times), not the senders' stamps,
        # so a skew between the drones' clocks cannot look like silence.
        newest = max((self.table.get(n).recv_t for n in names), default=now)
        conf = self.mcfg["loss_confirm_s"]
        for n in list(self.lost):                         # heard again: not lost after all
            e = self.table.get(n)
            if e is not None and e.recv_t > self.lost[n]:
                del self.lost[n]
                self.lost_version = getattr(self, "lost_version", 0) + 1      # decision 81
                self._last_cmd.pop(("LOST", n), None)
                self.log.event(now, "drone_found", node=self.name, drone=n)
                # A replacing spare that was only out of contact carries on replacing (T7r2 dry
                # run: without this the GCS forgot it and put it last in the landing order).
                saved = getattr(self, "_replacement_lost", None)
                if saved is not None and saved[0] == n and self.replacement is None and saved[1] not in self.replaced:
                    self.replacement = saved
                    self._replacement_lost = None
                    self.log.event(now, "relay_replacement_resumed", node=self.name, spare=n, lost=saved[1])
                self.command(("FOUND", n, now), {"cmd": "FOUND", "name": n, "v": self.lost_version}, now)
                if self.team is not None:
                    self.team.note(now, f"FOUND: {n} heard again (was out of contact)")
        silence = {}
        contact = getattr(self, "_contact_since", None)
        if contact is None:
            contact = self._contact_since = {}
        for n in self.alive(self.drones):
            e = self.table.get(n)
            if e is None:
                continue
            q = min(now, newest) - e.recv_t
            if q > 1.0:
                contact.pop(n, None)                      # a gap: contact starts again later
            else:
                contact.setdefault(n, now)
            if e.state in AIRBORNE_STATES:
                silence[n] = q
        chain_states = ("on_station", "sweeping", "stopping", "waiting_home")
        on_chain = [n for n in silence if self.table.get(n).state in chain_states]
        relays = sorted((n for n in on_chain if self.role_of.get(n, ("",))[0] == "relay"),
                        key=lambda n: self.role_of[n][1])
        surveyors = sorted((n for n in on_chain if self.role_of.get(n, ("",))[0] == "surveyor"),
                           key=lambda n: self.role_of[n][1])
        order = relays + surveyors
        confirm = []
        i = 0
        while i < len(order):
            if silence[order[i]] < conf:
                i += 1
                continue
            j = i
            while j + 1 < len(order) and silence[order[j + 1]] >= conf:
                j += 1
            if j == i:                                    # a run of one ...
                # ... with BOTH chain neighbours heard - continuously for loss_confirm_s, so the
                # burst of heartbeats right after the chain reconnects is no evidence (T7r2)
                def steady(m):
                    return silence[m] < conf and now - contact.get(m, now) >= conf
                inner_ok = i == 0 or steady(order[i - 1])
                outer_ok = j + 1 < len(order) and steady(order[j + 1])
                if inner_ok and (outer_ok or (j + 1 == len(order) and silence[order[i]] >= 3 * conf)):
                    confirm.append(order[i])
            i = j + 1
        # In transit (not on the chain): transit_confirm_s. T7r2 dry run, 20 % packet loss: the
        # far east surveyor, flying out, was silent 3.2 s; LOST after 3 s let the line START
        # without it, it was FOUND 0.7 s later and reached its lane 19 s behind the line (it
        # then cut a pass short and touched the fence at a turn). A drone still flying out
        # costs nothing to wait for; 10 s of silence is real evidence.
        conf_transit = self.mcfg.get("transit_confirm_s", conf)
        confirm += [n for n in silence if n not in on_chain and silence[n] >= conf_transit]
        # A drone on the ground always sends heartbeats too: one silent for ground_silent_s
        # (e.g. killed on its pad from the panel) is lost as well, so a launch never waits for it.
        for n in self.alive(self.drones):
            e = self.table.get(n)
            if e is not None and n not in silence and min(now, newest) - e.recv_t >= self.mcfg["ground_silent_s"]:
                silence[n] = min(now, newest) - e.recv_t
                confirm.append(n)
        for n in confirm:
            e = self.table.get(n)
            self.lost[n] = now
            self.lost_version = getattr(self, "lost_version", 0) + 1          # decision 81
            self.log.event(now, "drone_lost", node=self.name, drone=n, role=list(self.role_of.get(n, ("spare", None))),
                           silent_s=round(silence[n], 2), last_state=e.state,
                           last_xyz=[round(e.x, 1), round(e.y, 1), round(e.z, 1)])
            if self.team is not None:
                self.team.note(now, f"RELAY/DRONE LOST: {n} (silent {silence[n]:.1f} s)")
                self.team.state(now, n, "LOST", task=f"silent {silence[n]:.1f} s; confirmed by the GCS")
            if self.replacement and self.replacement[0] == n:
                self._replacement_lost = self.replacement     # restored if it is FOUND again
                self.replacement = None

    # ----- recall and landing -------------------------------------------------------------------
    def phase_recall(self, now):
        self.command(("RECALL", self.k), {"cmd": "RECALL", "stop_after_t": self.stop_after, "sortie": self.k}, now)
        up = self.launched()
        if up and all(self.st(n) == "waiting_home" for n in up):
            self.begin_trickle(up, now)
        elif not up and all(self.st(n) in GROUND_STATES for n in self.alive(self.drones)):
            self.after_landing(now)

    def begin_trickle(self, up, now):
        self._trickle = [n for n in self.landing_order() if n in up] + \
            [n for n in up if n not in self.landing_order()]
        self._trickle_i = 0
        self._sent_t, self._left_t = {}, {}
        self._trickle_wait = None
        self.log.event(now, "trickle_order", node=self.name, order=self._trickle, sortie=self.k)
        self.phase = "land"

    def route_block(self, n, i, clear_m=None):
        """T6j round 2 rule on the T7r2 routes (home_route): no drone sent home before n (and
        not landed) may still have route left within recall_route_clear_rsafe x R_SAFE of n
        (T12-3: within clear_m)."""
        rc = clear_m if clear_m is not None else self.mcfg.get("recall_route_clear_rsafe", 0) * self.params["R_SAFE"]
        if rc <= 0:
            return None
        en = self.table.get(n)
        y_stop = self.y_stop()
        for m in self._trickle[:i]:
            if self.st(m) in ("landed", "swapping", "ready") or m in self.lost:
                continue
            em = self.table.get(m)
            if em is None or en is None:
                return f"unknown:{m if em is None else n}"
            pts = [(em.x, em.y)] + home_route(self.plan, m, (em.x, em.y), y_stop, self.home_pad.get(m, (0, 0)))
            if em.state in ("pad_approach", "landing"):
                pts = [(em.x, em.y)]
            if route_distance(pts, (en.x, en.y)) < rc - 1e-9:
                return f"route:{m}"
        return None

    def y_stop(self):
        t0 = self.t0s.get(self.k)
        if t0 is None or self.stop_after is None:
            return 0.0
        later = [s for s in self.sched.starts if s >= self.stop_after - t0]
        return self.sched.ref(later[0] if later else self.sched.duration)[1]

    def trickle_block(self, n, now):
        """Why n may not be sent home yet (T6h/T6j rules, MissionGcs.trickle_block), on the
        T7r2 routes. A lost drone holds nobody back."""
        i = self._trickle.index(n)
        if self.mcfg.get("recall_offset"):
            return self.merge_block(n, i, now)
        if i == 0:
            return None
        prev = self._trickle[i - 1]
        if prev not in self.lost:
            left = self._left_t.get(prev)
            if left is None:
                return f"not_left:{prev}"
            if now - left < self.mcfg["recall_gap_s"]:
                return f"gap:{prev}"
            clear = self.mcfg.get("recall_clear_rsafe", 0) * self.params["R_SAFE"]
            if clear > 0 and self.st(prev) not in ("landed", "swapping", "ready"):
                ep, en = self.table.get(prev), self.table.get(n)
                if ep is None or en is None:
                    return f"unknown:{prev if ep is None else n}"
                if math.hypot(ep.x - en.x, ep.y - en.y) < clear - 1e-9:
                    return f"near:{prev}"
        return self.route_block(n, i)

    def merge_block(self, n, i, now):
        """T12-3: why drone n may not be sent home yet (None = it may). The drones going home fly
        recall_offset_m to the side of the stopped line and of the relay path (home_route), never
        over a drone still waiting there. So n's GO HOME comes once the drone before it has been
        sent (recall_offset_gap_s ago) and no drone sent earlier (and not landed) has any route
        left within R_SAFE + launch_stack_margin_m of n's position (sideways). n then climbs where
        it is and merges onto the track once the drone before it is level with it (the drone
        checks that itself from heartbeats: SortieMixin.merge_wait)."""
        if i > 0:
            prev = self._trickle[i - 1]
            if prev not in self.lost and self.st(prev) not in ("landed", "swapping", "ready"):
                sent = self._sent_t.get(prev)
                if sent is None:
                    return f"not_sent:{prev}"
                if now - sent < self.mcfg.get("recall_offset_gap_s", 2.0):
                    return f"gap:{prev}"
        return self.route_block(n, i, clear_m=self.params["R_SAFE"] + self.mcfg.get("launch_stack_margin_m", 4.0))

    def phase_land(self, now):
        order = self._trickle
        for m in self._sent_t:
            if m not in self._left_t and self.st(m) not in (None, "waiting_home"):
                self._left_t[m] = now
                self.log.event(now, "trickle_left", node=self.name, drone=m)
            if self.st(m) == "waiting_home":
                self.grant("home", [m], now)
        if self._trickle_i < len(order):
            n = order[self._trickle_i]
            if n in self.lost:
                self._trickle_i += 1
                return
            why = self.trickle_block(n, now)
            if why is None:
                self._sent_t[n] = now
                self._trickle_i += 1
                self._trickle_wait = None
                self.grant("home", [n], now)
                self.log.event(now, "trickle_go", node=self.name, drone=n, index=self._trickle_i - 1, sortie=self.k)
            elif why != self._trickle_wait:
                self._trickle_wait = why
                self.log.event(now, "trickle_wait", node=self.name, drone=n, reason=why)
        for n in self.alive(self.drones):          # a drone heard again (FOUND) or still out of
            if n not in order and self.st(n) in AIRBORNE_STATES:     # the order: home last
                order.append(n)
                self.log.event(now, "trickle_append", node=self.name, drone=n)
        if all(self.st(n) in ("landed", "swapping", "ready") or n in self.lost for n in order):
            self.after_landing(now)

    def after_landing(self, now):
        self.log.event(now, "sortie_landed", node=self.name, sortie=self.k)
        if self.mission_over:
            self.phase = "done"
        else:
            self.phase = "swap"

    # ----- between sorties ------------------------------------------------------------------------
    def phase_swap(self, now):
        crew = self.alive(self.formation)
        if all(self.st(n) == "ready" for n in crew):
            self.phase = "wait_launch"

    def phase_wait_launch(self, now):
        if getattr(self, "_next", None) is None:
            self._next = self.prepare_next_sortie(now)
        if now < self._next["launch_at"]:
            return
        nxt, self._next = self._next, None
        self.k += 1
        self.stop_after, self.t0 = None, None
        self.groups, self._group_i, self.turns = nxt["groups"], 0, None
        self.limit_rel[self.k] = nxt["sweep_limit_rel"]
        self.log.event(now, "sortie_begin", node=self.name, sortie=self.k, groups=self.groups,
                       planned_launch=round(nxt["launch_at"], 1), sweep_limit_rel=round(nxt["sweep_limit_rel"], 1),
                       sweep_until_limit=round(nxt["launch_at"] + nxt["sweep_limit_rel"], 1))
        self.phase = "launch"

    def prepare_next_sortie(self, now):
        """Who flies the next sortie, in which launch groups, when the launch starts and how
        long it may sweep (the planner's own models, mission/mission_plan.py, on the groups
        the GCS really has: a spare replacing a lost relay can add a group). Sortie 2 is
        timed backwards from sortie2_sweep_from_s (D49); later sorties launch at once."""
        from mission.mission_plan import landing_model, launch_model, sweep_end_limit
        k = self.k + 1
        self.launch_replace = {}
        # D50: a relay lost in an earlier sortie is replaced by the spare in THIS sortie's launch
        # (the GCS is completely free between sorties). The spare takes off from its own pad,
        # flies out like the others and lands on the lost relay's home pad.
        for dead in [n for n in self.lost if self.role_of.get(n, ("",))[0] == "relay" and n not in self.replaced]:
            spares = [x for x in self.spares if x not in self.lost and self.st(x) in GROUND_STATES]
            if not spares:
                break
            spare, key = spares[0], self.role_of[dead][1]
            self.replaced[dead] = spare
            self.role_of[spare] = ("relay", key)
            self.launch_replace[spare] = {"key": key, "pad": list(self.home_pad[dead]), "for": dead, "mid_sweep": False}
            self.formation[self.formation.index(dead)] = spare
            self.spares.remove(spare)
            self.log.event(now, "relay_replaced_at_launch", node=self.name, spare=spare, lost=dead, key=key, sortie=self.k)
            if self.team is not None:
                self.team.note(now, f"SORTIE {self.k}: spare {spare} flies as relay {key} for lost {dead}")
        crew = self.alive(self.formation)
        order = [n for n in reversed(self.landing_order()) if n in crew]
        pads = {n: (tuple(self.plan.spawn_pads[n]) if n in self.launch_replace else self.home_pad[n]) for n in order}
        groups = pair_groups(order, pads, self.plan.pad_sep_m, self.mcfg["launch_group_max"])
        plan, cfg = self.plan, self.cfg
        roles = dict(plan.roles)
        for n in self.launch_replace:
            roles[n] = self.role_of[n]
        view = _PlanView(plan, roles)
        tk, _os, st = launch_model(view, cfg, groups, lambda n: pads[n], self.params["R_SAFE"])
        land = landing_model(view, cfg, self.params, [n for n in self.landing_order() if n in crew],
                             lambda n: self.home_pad[n], self.tl["pass_s"])
        limit_rel, _cap = sweep_end_limit(cfg, self.params, tk, land)
        if k == 2:
            launch_at = self.mcfg["sortie2_sweep_from_s"] - st - self.mcfg["sortie2_launch_slack_s"]
        else:
            launch_at = now
        self.log.event(now, "sortie_planned", node=self.name, sortie=k, groups=groups, start_rel=round(st, 1),
                       launch_at=round(launch_at, 1), sweep_limit_rel=round(limit_rel, 1),
                       sweep_until_limit=round(launch_at + limit_rel, 1))
        return {"groups": groups, "launch_at": max(now, launch_at), "sweep_limit_rel": limit_rel}

    def phase_done(self, now):
        pass

    # ----- reports (D48 f) -------------------------------------------------------------------------
    def receive_report(self, msg, now):
        new = msg.payload["id"] not in self.reports
        super().receive_report(msg, now)
        if not new:
            return
        p = msg.payload
        self.reports_meta[p["id"]] = {"pose": p.get("pose"), "confidence": p.get("confidence"),
                                      "drone": p["drone"], "receive_t": now, "detect_t": p["detect_t"],
                                      "confirm_t": p.get("confirm_t")}
        if self.poi_rows:
            self.poi_rows[-1].update({"pose": p.get("pose"), "confidence": p.get("confidence")})
        if self.team is not None:
            self.team.report(now, p, images=self.poi_rows[-1].get("images", []),
                             relays=list(getattr(msg, "route", []) or []))
            # the acknowledgement: the id goes onto the REPORTED_LIST the GCS floods
            self.team.comms(now, "GCS", "*", "REPORT_ACK", {"id": p["id"], "via": "REPORTED_LIST",
                                                            "reported": sorted(self.reports)})


class _PlanView:
    """The plan as the GCS knows it now: the same plan with the roles of replacements."""

    def __init__(self, plan, roles):
        self._plan, self.roles = plan, roles

    def __getattr__(self, name):
        return getattr(self._plan, name)
