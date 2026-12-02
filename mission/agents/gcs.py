"""
gcs.py - the ground control station (SPEC sections 6 and 7).

Two parts:
  * GcsAgent (task T5): the GCS as a radio node. Everything it knows about the drones
    comes from their heartbeats; everything it tells them is a COMMAND flood. See its
    docstring below.
  * GCS (task T4, kept for t4_survey): reports arrive DIRECTLY by a function call. The GCS
  * keeps the list of reported marker ids (a repeat is ignored and counted),
  * saves each report's two images,
  * logs one row per report in reports.csv, including the latency
    = GCS receive time - detection time, both on the common sim clock (SPEC 2).
"""

import csv
import math
import os
import threading
import time
from dataclasses import dataclass

from mission.agents.base import ON_STATION_STATES, Agent


@dataclass
class Report:
    """One POI report (SPEC 7 / 8.4)."""
    marker_id: int
    x: float                 # estimated position, ENU metres
    y: float
    detect_time_s: float     # sim time of the first confirming frame
    drone: str
    n_frames: int            # frames averaged into the estimate
    crop_jpeg: bytes         # 128 x 128 crop around the marker
    frame_jpeg: bytes        # whole frame at 320 x 240


class GCS:
    FIELDS = ["marker_id", "x", "y", "detect_time_s", "receive_time_s", "latency_s",
              "drone", "n_frames", "crop_bytes", "frame_bytes", "crop_file", "frame_file"]

    def __init__(self, run_dir, clock):
        """run_dir: where reports.csv and images/ go. clock(): the common sim clock."""
        self.clock = clock
        self.images_dir = os.path.join(run_dir, "images")
        os.makedirs(self.images_dir, exist_ok=True)
        self._file = open(os.path.join(run_dir, "reports.csv"), "w", newline="")
        self._out = csv.DictWriter(self._file, fieldnames=self.FIELDS)
        self._out.writeheader()
        self._lock = threading.Lock()
        self.reports = {}        # marker id -> Report
        self.repeats = 0

    def reported_ids(self):
        """The ids already reported (later broadcast over the radio, SPEC 7)."""
        with self._lock:
            return set(self.reports)

    def receive(self, report):
        """A report arrives. Returns True if it was new."""
        now = self.clock()
        with self._lock:
            if report.marker_id in self.reports:
                self.repeats += 1
                return False
            self.reports[report.marker_id] = report
            crop = f"report_{report.marker_id}_crop.jpg"
            frame = f"report_{report.marker_id}_frame.jpg"
            with open(os.path.join(self.images_dir, crop), "wb") as f:
                f.write(report.crop_jpeg)
            with open(os.path.join(self.images_dir, frame), "wb") as f:
                f.write(report.frame_jpeg)
            self._out.writerow({
                "marker_id": report.marker_id, "x": f"{report.x:.3f}", "y": f"{report.y:.3f}",
                "detect_time_s": f"{report.detect_time_s:.3f}", "receive_time_s": f"{now:.3f}",
                "latency_s": f"{now - report.detect_time_s:.3f}", "drone": report.drone,
                "n_frames": report.n_frames, "crop_bytes": len(report.crop_jpeg),
                "frame_bytes": len(report.frame_jpeg), "crop_file": crop, "frame_file": frame})
            self._file.flush()
            return True

    def close(self):
        self._file.close()


# ---------------------------------------------------------------------------
# Task T5: the GCS as an agent on the radio.
# ---------------------------------------------------------------------------
class GcsAgent(Agent):
    """The GCS agent. Phases (SPEC 6), all decided from heartbeats:

      wait_start  (only with panel.wait_for_start) wait on the pads until the control
               panel's "Start mission" is pressed (request_start).
      launch   grant "launch" to one drone at a time, in plan.launch_order. The next
               grant waits until the previous drone is at transit height and at least
               apron_clear_m from its pad (the apron lock).
      form     wait until every drone reports "on_station".
      start    flood START with t0 = now + start_delay_s, repeated every
               command_repeat_s until every drone reports "sweeping".
      sweep    receive reports; at t0 + sweep_s, or when the control panel's "Recall"
               is pressed (request_recall), go to recall.
      recall   flood RECALL (stop at the first turn point after now + 1 s), repeated
               until every drone has stopped or is stopping.
      home     grant "home" to one drone at a time (plan.home_order), the next once the
               previous is landing; grant "land" to a holding drone once every drone
               before it has landed (apron lock again).
      done     every drone landed.
    Throughout: REPORTED_LIST flood every reported_list_period_s; every POI_REPORT
    is logged in pois.csv with its image."""

    role = "gcs"
    START_DELAY_S = 2.0

    def __init__(self, stack, plan, cfg, clock, log, sweep_s, wait_for_start=False):
        super().__init__("GCS", stack, plan, cfg, clock, log)
        self.state = "running"
        self.sweep_s = sweep_s
        self.drones = list(plan.roles)
        self.phase = "wait_start" if wait_for_start else "launch"
        self._start_requested = False         # set by the control panel (another thread)
        self._recall_requested = False
        self.loop_count = 0                   # iterations of run() (mission loop speed, T5b)
        self.poi_rows = []                    # every new report, for the control panel display
        self.t0 = None
        self.stop_after = None
        self.reports = {}                     # id -> receive time
        self.repeats = 0
        self._launch_i = 0
        self._home_i = 0
        self._last_cmd = {}                   # key -> last send time (for repeating)

    def own_position(self):
        return self.plan.gcs_xyz

    def drone_state(self, name):
        e = self.table.get(name)
        return e.state if e else None

    def command(self, key, payload, now):
        """Flood a COMMAND, at most once every command_repeat_s for the same key."""
        last = self._last_cmd.get(key)
        if last is None or now - last >= self.acfg["command_repeat_s"]:
            self.stack.flood("COMMAND", payload, self.cfg["radio"]["size_bytes"]["COMMAND"])
            self._last_cmd[key] = now
            if last is None:
                self.log.event(now, "command_sent", node=self.name, **{k: v for k, v in payload.items()})

    def grant(self, what, name, now):
        self.command((what, name), {"cmd": "GRANT", "what": what, "to": name}, now)

    # ----- reports ------------------------------------------------------------
    def receive_report(self, msg, now):
        p = msg.payload
        if p["id"] in self.reports:
            self.repeats += 1
            self.log.event(now, "report_repeat", node=self.name, report_id=p["id"], msg_id=msg.msg_id)
            return
        self.reports[p["id"]] = now
        # T5's fake reports carry a PNG of random noise (T5b; T5 used raw bytes, .bin).
        image = f"report_{p['id']}_{'fake.png' if p.get('fake') else 'frame.jpg'}"
        self.log.save_image(image, p["image"])
        self.poi_rows.append({"id": p["id"], "detect_t": p["detect_t"], "receive_t": now,
                              "latency_s": now - p["detect_t"], "x": p["x"], "y": p["y"],
                              "drone": p["drone"], "image": image, "image_bytes": len(p["image"])})
        self.log.poi(now, report_id=p["id"], detect_time_s=p["detect_t"], receive_time_s=now,
                     latency_s=now - p["detect_t"], est_x=p["x"], est_y=p["y"], drone=p["drone"],
                     detect_gps_s=p.get("detect_gps_s"), msg_id=msg.msg_id, image_bytes=len(p["image"]),
                     image_file=image, fake=int(p.get("fake", False)))

    # ----- requests from the control panel (task T5b) ---------------------------------
    # The panel runs in another thread. It only sets a flag; this agent acts on it in its
    # own loop and sends everything through the radio, like any other command. Returns
    # (accepted, message) for the panel to show.
    def request_start(self, source="panel"):
        if self.phase != "wait_start":
            return False, f"the mission has already started (phase: {self.phase})"
        self._start_requested = True
        self.log.event(self.clock(), "start_requested", node=self.name, source=source)
        return True, "start requested: the GCS begins the launch"

    def request_recall(self, source="panel"):
        if self.phase not in ("start", "sweep"):
            return False, f"recall works only once the line is sweeping (phase: {self.phase})"
        if self._recall_requested:
            return False, "recall was already requested"
        self._recall_requested = True
        self.log.event(self.clock(), "recall_requested", node=self.name, source=source)
        return True, "recall requested: the GCS floods RECALL through the radio"

    # ----- the phases ------------------------------------------------------------
    def run(self):
        list_period = self.acfg["reported_list_period_s"]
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
                next_list = now + list_period
            old = self.phase
            getattr(self, "phase_" + self.phase)(now)
            if self.phase != old:
                self.log.event(now, "gcs_phase", node=self.name, phase=self.phase)
            if self.phase == "done":
                return
            time.sleep(0.05)

    def phase_wait_start(self, now):
        if self._start_requested:
            self.phase = "launch"

    def phase_launch(self, now):
        name = self.plan.launch_order[self._launch_i]
        e = self.table.get(name)
        if e is None or e.state == "ground":
            self.grant("launch", name, now)
            return
        px, py = self.plan.pads[name]
        if e.z >= self.plan.out_alt - 2.0 and math.hypot(e.x - px, e.y - py) >= self.plan.apron_clear_m:
            self.log.event(now, "apron_released", node=self.name, drone=name)
            self._launch_i += 1
            if self._launch_i == len(self.plan.launch_order):
                self.phase = "form"

    def phase_form(self, now):
        if all(self.drone_state(n) == "on_station" for n in self.drones):
            self.t0 = now + self.START_DELAY_S
            self.phase = "start"

    def phase_start(self, now):
        self.command("START", {"cmd": "START", "t0": self.t0}, now)
        if all(self.drone_state(n) == "sweeping" for n in self.drones):
            self.phase = "sweep"

    def phase_sweep(self, now):
        if now >= self.t0 + self.sweep_s or self._recall_requested:
            self.stop_after = now + 1.0
            self.phase = "recall"

    def phase_recall(self, now):
        self.command("RECALL", {"cmd": "RECALL", "stop_after_t": self.stop_after}, now)
        if all(self.drone_state(n) in ("stopping", "waiting_home") for n in self.drones):
            self.phase = "home"

    def phase_home(self, now):
        order = self.plan.home_order
        if self._home_i < len(order):
            name = order[self._home_i]
            prev_ok = self._home_i == 0 or self.drone_state(order[self._home_i - 1]) in ("landing", "landed")
            if prev_ok and self.drone_state(name) == "waiting_home":
                self.grant("home", name, now)
            elif self.drone_state(name) not in (None, "waiting_home", "stopping", "sweeping"):
                self._home_i += 1                       # it has left: next one
        for i, name in enumerate(order):
            if self.drone_state(name) == "holding" and all(self.drone_state(m) == "landed" for m in order[:i]):
                self.grant("land", name, now)
        if all(self.drone_state(n) == "landed" for n in self.drones):
            self.phase = "done"

    def phase_done(self, now):
        pass
