"""
ground.py - the GCS agent of the full mission (task T6a; SPEC 6, D22, D25).

Everything it knows about the drones comes from their heartbeats; everything it tells them
is a COMMAND flood (repeated every command_repeat_s). Phases:

  wait_start  (panel.wait_for_start only) until "Start mission" is pressed
  launch      grant "launch" to one launch group at a time (plan.launch_groups); the next
              group goes once every member of this one is at transit height and
              apron_clear_m from its pad (apron lock, per group)
  form        every drone "on_station"
  start       flood START (t0 = now + 2 s) until every surveyor sweeps and every relay
              shows it has START
  sweep       end condition (SPEC 6): (a) roi_count markers reported, or (b) the mission
              time limit the planner computed (plan.sweep_end_after_first_takeoff_s after
              the first take-off), or the panel's Recall
  recall      flood RECALL (works in ANY phase: drones on the ground stay there; drones in
              the air finish their outbound leg, stop, and come home) until every
              launched drone is "waiting_home"
  home        flood HOME: the stop y, the order along the spine (queue points), and the
              common times to climb and to start along the spine
  land        grant "land" from the head of the queue; consecutive drones whose pads are
              >= parallel_pad_sep_m apart go together (D25). The queue moves up as drones
              leave it (each drone counts the grants). The next group goes once the
              previous one is over its pads and below back_alt - (R_SAFE + 3) - 5 m; the
              separation hold does the rest. T6g (calm landing): and only once the group's
              drones hold queue points 0, 1, ... (group_at_front).
  done        every launched drone landed

T6h (D32, recall_mode "trickle", the default): there is no "home" phase and no queue. Once
every launched drone waits at its working position, the GCS goes straight to "land" and
sends GO HOME (GRANT "home") to one drone at a time from the far east end of the chain,
relays last (begin_trickle, trickle_block). recall_mode "queue" keeps the T6g landing queue.
"""

import math
import time

from mission.agents.base import Agent
from mission.speed_loop import next_cruise
from mission.sweep import LineSchedule


class MissionGcs(Agent):
    role = "gcs"
    START_DELAY_S = 2.0

    def __init__(self, stack, plan, cfg, clock, log, params, wait_for_start=False):
        super().__init__("GCS", stack, plan, cfg, clock, log)
        self.params, self.mcfg = params, cfg["mission"]
        self.state = "running"
        self.drones = list(plan.roles)
        self.phase = "wait_start" if wait_for_start else "launch"
        self._start_requested = False
        self._recall_requested = None          # source of the recall request
        self.loop_count = 0
        self.poi_rows = []
        self.reports = {}
        self.repeats = 0
        self.t0 = None
        self.stop_after = None
        self.first_takeoff = None
        self.end_reason = None
        self.times = {}                        # milestones (sim s) for summary.json
        self._group_i = 0
        self._last_cmd = {}
        self.home = None
        self._land_groups = None
        self._land_i = 0
        self.speed = cfg["speed_mps"]
        self.sched = LineSchedule(plan.x_near, plan.y_turn, *plan.route_args)
        self.speed_history = []                # [{seg, v, highest_peak_of_seg-2 ...}]
        self._speed_decided = set()

    def own_position(self):
        return self.plan.gcs_xyz

    def st(self, n):
        e = self.table.get(n)
        return e.state if e else None

    def command(self, key, payload, now):
        last = self._last_cmd.get(key)
        if last is None or now - last >= self.acfg["command_repeat_s"]:
            self.stack.flood("COMMAND", payload, self.cfg["radio"]["size_bytes"]["COMMAND"])
            self._last_cmd[key] = now
            if last is None:
                self.log.event(now, "command_sent", node=self.name, **payload)

    def grant(self, what, names, now):
        self.command((what, tuple(names)), {"cmd": "GRANT", "what": what, "to": list(names)}, now)

    # ----- panel requests -------------------------------------------------------
    def request_start(self, source="panel"):
        if self.phase != "wait_start":
            return False, f"the mission has already started (phase: {self.phase})"
        self._start_requested = True
        self.log.event(self.clock(), "start_requested", node=self.name, source=source)
        return True, "start requested: the GCS begins the launch"

    def request_recall(self, source="panel"):
        if self.phase in ("recall", "home", "land", "done"):
            return False, f"already recalling (phase: {self.phase})"
        if self._recall_requested:
            return False, "recall was already requested"
        self._recall_requested = source
        self.log.event(self.clock(), "recall_requested", node=self.name, source=source, phase=self.phase)
        return True, "recall requested: the GCS floods RECALL through the radio"

    # ----- reports ------------------------------------------------------------------
    def receive_report(self, msg, now):
        """A POI report. Real reports carry two images (SPEC 7): 'crop' and 'frame'."""
        p = msg.payload
        if p["id"] in self.reports:
            self.repeats += 1
            self.log.event(now, "report_repeat", node=self.name, report_id=p["id"], msg_id=msg.msg_id)
            return
        self.reports[p["id"]] = now
        files = []
        for key in ("crop", "frame"):
            if p.get(key):
                ext = "png" if p[key][:4] == b"\x89PNG" else "jpg"
                fname = f"report_{p['id']}_{key}.{ext}"
                self.log.save_image(fname, p[key])
                files.append(fname)
        size = sum(len(p.get(k) or b"") for k in ("crop", "frame"))
        # T6b: the 10 s budget is counted from the CONFIRMING frame (task T6b acceptance 5).
        confirm_t = p.get("confirm_t")
        from_confirm = now - confirm_t if confirm_t is not None else None
        self.poi_rows.append({"id": p["id"], "detect_t": p["detect_t"], "receive_t": now,
                              "latency_s": now - p["detect_t"], "confirm_t": confirm_t,
                              "latency_from_confirm_s": from_confirm, "x": p["x"], "y": p["y"],
                              "drone": p["drone"], "image": files[0] if files else "", "images": files,
                              "image_bytes": size})
        self.log.poi(now, report_id=p["id"], detect_time_s=p["detect_t"], receive_time_s=now,
                     latency_s=now - p["detect_t"], est_x=p["x"], est_y=p["y"], drone=p["drone"],
                     detect_gps_s=p.get("detect_gps_s"), msg_id=msg.msg_id, image_bytes=size,
                     image_file=";".join(files), fake=int(p.get("fake", False)),
                     confirm_time_s=confirm_t, latency_from_confirm_s=from_confirm, n_images=len(files))
        self.log.event(now, "report_received", node=self.name, report_id=p["id"], drone=p["drone"],
                       latency_from_confirm_s=round(from_confirm, 3) if from_confirm is not None else None)

    def poi_rows_brief(self):
        """Every report received, without image bytes (for summary.json)."""
        return [{k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()} for r in self.poi_rows]

    # ----- loop -------------------------------------------------------------------------
    def run(self):
        next_list = None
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
            if self.first_takeoff is None and any(self.st(n) not in (None, "ground") for n in self.drones):
                self.first_takeoff = now
                self.times["first_takeoff"] = now
            if self._recall_requested and self.phase in ("wait_start", "launch", "form", "start", "sweep"):
                self.begin_recall(now, self._recall_requested)
            old = self.phase
            getattr(self, "phase_" + self.phase)(now)
            if self.phase != old:
                self.times[self.phase] = now
                self.log.event(now, "gcs_phase", node=self.name, phase=self.phase)
            if self.phase == "done":
                return
            time.sleep(0.05)

    def begin_recall(self, now, why):
        self.end_reason = why
        if self.t0 is not None and now >= self.t0 - 0.5:
            self.stop_after = now + 1.0
        else:
            self.stop_after = now          # not sweeping yet: stop at once
        self.log.event(now, "mission_end", node=self.name, reason=why, phase=self.phase)
        self.phase = "recall"

    def phase_wait_start(self, now):
        if self._start_requested:
            self.phase = "launch"

    def phase_launch(self, now):
        groups = self.plan.launch_groups
        g = groups[self._group_i]
        if any(self.st(n) in (None, "ground") for n in g):
            self.grant("launch", g, now)
            return
        ok = True
        for n in g:
            e = self.table.get(n)
            px, py = self.plan.pads[n]
            if not (e.z >= self.plan.out_alt - 2.0 and math.hypot(e.x - px, e.y - py) >= self.plan.apron_clear_m):
                ok = False
        if ok:
            self.log.event(now, "apron_released", node=self.name, group=g)
            self._group_i += 1
            if self._group_i == len(groups):
                self.phase = "form"

    def phase_form(self, now):
        if all(self.st(n) == "on_station" for n in self.drones):
            self.t0 = now + self.START_DELAY_S
            self.phase = "start"

    def _has_start(self, n):
        e = self.table.get(n)
        if e is None:
            return False
        if self.plan.roles[n][0] == "relay":
            return bool(e.extra.get("started"))
        return e.state == "sweeping"

    def phase_start(self, now):
        self.command("START", {"cmd": "START", "t0": self.t0}, now)
        if all(self._has_start(n) for n in self.drones):
            self.phase = "sweep"

    def speed_loop(self, now):
        """D20: after segment k ends, take the highest peak any surveyor measured on it
        (their heartbeats) and set the cruise of segment k + 2 (it starts at least one
        whole pass later, so every agent has it in time)."""
        if self.t0 is None or now < self.t0 or not self.mcfg.get("speed_loop", True):
            return                          # T6h (D32): speed loop off, fixed cruise
        cur = self.sched.segment_at(now - self.t0)
        k = cur - 1
        if k < 1 or k in self._speed_decided:      # segment 0 is the half pass from y = 0
            return
        surveyors = [n for n, r in self.plan.roles.items() if r[0] == "surveyor"]
        peaks = []
        for n in surveyors:
            e = self.table.get(n)
            p = (e.extra.get("peaks") or {}).get(str(k)) if e else None
            if p is None:
                if now - self.t0 - self.sched.starts[cur] < 10.0:
                    return                          # wait a little for every surveyor's report
                continue
            peaks.append(p)
        self._speed_decided.add(k)
        if not peaks:
            return
        high = max(peaks)
        v_now = self.sched.speed_of(k + 1)
        v = next_cruise(v_now, high, self.mcfg)
        self.sched.set_speed(k + 2, v)
        self.speed_history.append({"seg": k, "cruise_on_seg": self.sched.speed_of(k), "highest_peak": round(high, 3),
                                   "reports": len(peaks), "next_seg": k + 2, "next_cruise": v})
        self.log.event(now, "speed_decision", node=self.name, **self.speed_history[-1])
        self._speed_cmd = {"cmd": "SPEED", "seg": k + 2, "v": v}

    def phase_sweep(self, now):
        if self.mcfg.get("lab_mode"):                  # T6j recall lab: no sweep
            return self.phase_lab(now)
        self.speed_loop(now)
        if getattr(self, "_speed_cmd", None):
            self.command(("SPEED", self._speed_cmd["seg"]), self._speed_cmd, now)
        if len(self.reports) >= self.plan.roi_count:
            self.begin_recall(now, "all_markers_reported")
        elif self.first_takeoff is not None and now >= self.first_takeoff + self.plan.sweep_end_after_first_takeoff_s:
            self.begin_recall(now, "time_limit")

    def phase_lab(self, now):
        """T6j recall lab (a test profile): the surveyors fly straight to their spots at one
        turn point; RECALL once every surveyor has reported "lab_at_turn" (heartbeats) for
        lab_hold_s. The sweep time limit still applies as a backstop."""
        surveyors = [n for n in self.drones if self.plan.roles[n][0] == "surveyor"]
        if all(self.st(n) == "lab_at_turn" for n in surveyors):
            self._lab_ready = getattr(self, "_lab_ready", None) or now
            if now - self._lab_ready >= self.mcfg.get("lab_hold_s", 5.0):
                self.begin_recall(now, "lab_at_turn")
        elif self.first_takeoff is not None and now >= self.first_takeoff + self.plan.sweep_end_after_first_takeoff_s:
            self.begin_recall(now, "time_limit")

    def launched(self):
        return [n for n in self.drones if self.st(n) not in (None, "ground")]

    def phase_recall(self, now):
        self.command("RECALL", {"cmd": "RECALL", "stop_after_t": self.stop_after}, now)
        up = self.launched()
        if up and all(self.st(n) == "waiting_home" for n in up) and self.trickle_mode():
            self.begin_trickle(up, now)
        elif up and all(self.st(n) == "waiting_home" for n in up):
            if self.t0 is not None and self.stop_after > self.t0:
                route = self.sched
                later = [s for s in route.starts if s >= self.stop_after - self.t0]
                y_stop = route.ref(later[0] if later else route.duration)[1]
            else:
                y_stop = 0.0
            order = [n for n in self.plan.spine_order if n in up]
            climb = (self.plan.back_alt - self.plan.alt) / self.mcfg["climb_mps"]
            t_go = now + 2.0
            self.home = {"cmd": "HOME", "y_stop": round(y_stop, 3), "order": order, "t_go": t_go,
                         "t_spine": t_go + climb + self.mcfg["settle_s"] + 5.0,
                         # T6c 3c: everyone airborne is now waiting to go home (nobody is
                         # flying out at 45 m), so the 45 m layer is free for the return.
                         "alt_layers": bool(self.mcfg["alternate_return_layers"])}
            self.phase = "home"
        elif not up:
            self.phase = "done"

    def phase_home(self, now):
        self.command("HOME", self.home, now)
        order = self.home["order"]
        if all(self.st(n) == "holding" for n in order):
            self._land_groups = self.land_groups(order)
            self.log.event(now, "land_groups", node=self.name, groups=self._land_groups)
            self.phase = "land"

    def land_groups(self, order):
        """Consecutive drones in queue order whose pads are far enough apart land together."""
        sep, gmax = self.mcfg["parallel_pad_sep_m"], self.mcfg["launch_group_max"]
        groups, cur = [], []
        for n in order:
            if cur and (len(cur) >= gmax or any(math.dist(self.plan.pads[n], self.plan.pads[m]) < sep - 1e-9
                                                for m in cur)):
                groups.append(cur)
                cur = []
            cur.append(n)
        if cur:
            groups.append(cur)
        return groups

    # ----- T6h (D32): trickle recall ------------------------------------------------------
    def trickle_mode(self):
        return self.mcfg.get("recall_mode", "queue") == "trickle"

    def begin_trickle(self, up, now):
        """Everyone airborne waits at its working position. GO HOME goes one drone at a time
        from the far (east) end of the chain, relays last (their order along the spine,
        reversed: surveyors east to west, then relays far to near)."""
        self._trickle = [n for n in reversed(self.plan.spine_order) if n in up]
        self._trickle_i = 0
        self._sent_t, self._left_t = {}, {}
        self._trickle_wait = None
        self.log.event(now, "trickle_order", node=self.name, order=self._trickle)
        self.phase = "land"

    def trickle_block(self, n, now):
        """Why drone n may not be sent home yet, or None. From heartbeats only:
          * the previous drone must have been on its way (heard leaving its working position)
            for at least recall_gap_s;
          * D34 (a): and it must be at least recall_clear_rsafe x R_SAFE (40 m) away
            sideways from n (n climbs straight up where it waits), unless it has landed;
          * T6j round 2 (D35, the release follows real progress): no drone sent home before
            n and not landed yet may still have any of its route home left within
            recall_route_clear_rsafe x R_SAFE (40 m) sideways of n's working position. The
            route is the one that drone will fly (mission/agents/flight.py trickle_route) from
            where its heartbeat says it is. Why (round 1, lanes 10 and 12): a drone stalled on
            its climb, the next one was sent on the fixed 25 s gap, and the stalled one then
            flew over it while it climbed (19.2 m). A drone that is late, stalled or giving
            way now simply holds the next GO HOME back until it has passed;
          * n's pad must be at least recall_pad_sep_m (24 m, D25) from the pad of every
            drone descending onto its pad now (state "landing", until it has landed)."""
        i = self._trickle.index(n)
        if i > 0:
            prev = self._trickle[i - 1]
            left = self._left_t.get(prev)
            if left is None:
                return f"not_left:{prev}"
            if now - left < self.mcfg["recall_gap_s"]:
                return f"gap:{prev}"
            # D34 (a): and the previous drone must be clear of our climb column sideways
            # (positions from heartbeats only). A landed drone is on its pad: always clear.
            clear = self.mcfg.get("recall_clear_rsafe", 0) * self.params["R_SAFE"]
            if clear > 0 and self.st(prev) != "landed":
                ep, en = self.table.get(prev), self.table.get(n)
                if ep is None or en is None:
                    return f"unknown:{prev if ep is None else n}"
                if math.hypot(ep.x - en.x, ep.y - en.y) < clear - 1e-9:
                    return f"near:{prev}"
            why = MissionGcs.route_block(self, n, i)    # (called this way so test stubs work)
            if why:
                return why
        sep = self.mcfg["recall_pad_sep_m"]
        for m in self._sent_t:
            if self.st(m) == "landing" and math.dist(self.plan.pads[n], self.plan.pads[m]) < sep - 1e-9:
                return f"pad:{m}"
        return None

    def route_block(self, n, i):
        """T6j round 2: "route:<m>" if a drone m sent home before n (and not landed) still has
        route left within recall_route_clear_rsafe x R_SAFE of n's working position, else
        None. Heartbeat positions only (rule 12). Needs the real plan's routes (pads, roles,
        x_near); test stubs of the older rules without them skip this rule."""
        rc = self.mcfg.get("recall_route_clear_rsafe", 0) * self.params["R_SAFE"]
        if rc <= 0 or not hasattr(self.plan, "roles"):
            return None
        from mission.agents.flight import trickle_route        # (here: no import loop)
        from mission.mission_plan import route_distance
        mode = self.mcfg.get("recall_route", "straight")
        en = self.table.get(n)
        for m in self._trickle[:i]:
            if self.st(m) == "landed":
                continue
            em = self.table.get(m)
            if em is None or en is None:
                return f"unknown:{m if em is None else n}"
            pts = [(em.x, em.y)] + trickle_route(self.plan, m, (em.x, em.y), mode)
            if route_distance(pts, (en.x, en.y)) < rc - 1e-9:
                return f"route:{m}"
        return None

    def phase_land_trickle(self, now):
        order = self._trickle
        for m in self._sent_t:                         # when did each drone sent home leave?
            if m not in self._left_t and self.st(m) not in (None, "waiting_home"):
                self._left_t[m] = now
                self.log.event(now, "trickle_left", node=self.name, drone=m)
            if self.st(m) == "waiting_home":           # not heard leaving yet: repeat
                self.grant("home", [m], now)
        if self._trickle_i < len(order):
            n = order[self._trickle_i]
            why = self.trickle_block(n, now)
            if why is None:
                self._sent_t[n] = now
                self._trickle_i += 1
                self._trickle_wait = None
                self.grant("home", [n], now)
                self.log.event(now, "trickle_go", node=self.name, drone=n, index=self._trickle_i - 1)
            elif why != self._trickle_wait:
                self._trickle_wait = why
                self.log.event(now, "trickle_wait", node=self.name, drone=n, reason=why)
        if all(self.st(n) == "landed" for n in order):
            self.phase = "done"

    def phase_land(self, now):
        if getattr(self, "_trickle", None) is not None:
            return self.phase_land_trickle(now)
        groups = self._land_groups
        if self._land_i < len(groups):
            g = groups[self._land_i]
            # The previous group must be over its pads and low enough that this group,
            # flying in at the return layer, stays R_SAFE + hold_extra_m above it.
            gate = self.plan.back_alt - (self.params["R_SAFE"] + self.mcfg["hold_extra_m"]) - 5.0
            prev_ok = self._land_i == 0 or all(
                self.st(n) == "landed" or (self.st(n) == "landing" and self.table.get(n).z < gate)
                for n in groups[self._land_i - 1])
            if prev_ok and all(self.st(n) == "holding" for n in g) and not self.group_at_front(g):
                prev_ok = False             # T6g: not granted yet, and not at the front yet
            if prev_ok:
                self.grant("land", g, now)
                if all(self.st(n) not in ("holding",) for n in g):
                    self._land_i += 1
        for gi in range(self._land_i):                     # keep repeating earlier grants
            if any(self.st(n) == "holding" for n in groups[gi]):
                self.grant("land", groups[gi], now)
        if all(self.st(n) == "landed" for n in self.home["order"]):
            self.phase = "done"

    def group_at_front(self, g):
        """T6g (calm landing, D31): the group is granted only once its drones report (their
        heartbeats) that they hold queue points 0, 1, ... in order and have finished moving.
        Why: queued drones now move up one at a time, so without this the GCS granted a group
        while one of its drones was still 4 points back; with two empty points between drones
        (105 m > R_COMM) it never heard the grant and the queue behind it was cut off from
        the GCS (T6g dry runs). The T6e landing (calm_landing false) did not wait."""
        if not self.mcfg.get("calm_landing", False):
            return True
        for i, n in enumerate(g):
            e = self.table.get(n)
            if e is None or e.state != "holding" or e.extra.get("queue") != i or e.extra.get("queue_moving"):
                return False
        return True

    def phase_done(self, now):
        pass
