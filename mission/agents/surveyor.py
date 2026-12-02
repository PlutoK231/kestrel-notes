"""
surveyor.py - a surveyor drone in the line (task T5; SPEC 9).

On station: target = (x of its lane, y_ref(t - t0), 20 m) with velocity and acceleration
feed-forward from the shared, smoothed line route (sweep.line_route), yaw 0, sent at
route_rate_hz. Every surveyor computes the same schedule from the same START time t0,
so the line stays straight with no messages (SPEC 4.3).

RECALL: keep flying to the next turn point (every route segment ends at rest there),
hold there, and wait until nearly stopped: state "waiting_home" (T4c follow-up: the
drone is at rest on its route before it climbs).

T5 fake reports (no camera yet): the EASTMOST surveyor sends a POI_REPORT with a dummy
image every fake_report_every_s sim seconds after START, reliably to the GCS. As in
SPEC 7, it re-sends a report every report_resend_s until the GCS's REPORTED_LIST has it.
"""

import os
import time

from mission.agents.drone import HEADING, DroneAgent
from mission.sweep import line_route


class Surveyor(DroneAgent):

    def __init__(self, name, stack, plan, cfg, log, drone, fake_reports=False):
        super().__init__(name, stack, plan, cfg, log, drone)
        self.x = plan.lane_x[self.index]
        self.route = line_route(self.x, plan.y_turn, *plan.route_args)
        self.fake_reports = fake_reports
        tcfg = cfg["t5_formation"]
        self.report_every = tcfg["fake_report_every_s"]
        self.image_bytes = tcfg["fake_image_bytes"]
        self.pending = {}                  # report id -> [payload, last send time, sends]

    def rest_point(self):
        return self.x, 0.0

    def on_station(self):
        d, alt = self.drone, self.plan.alt
        self.wait_for(lambda: self.t0 is not None, "START")
        tick = 1.0 / d.motion.rate_hz
        next_tick, next_report, n_reports = None, None, 0
        stopping = False
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            if now < self.t0:
                time.sleep(0.02)
                continue
            if self.state == "on_station":
                self.set_state("sweeping")
                next_tick, next_report = now, self.t0 + self.report_every
            if self.stop_after is not None and not stopping:
                stopping = True
                self.set_state("stopping", stop_tau=round(self.stop_tau(self.route), 3))
            tau = now - self.t0
            end = self.stop_tau(self.route)
            if tau >= end:                                   # at rest at the turn point
                x, y, *_ = self.route.ref(end)
                self.step(self.gov.send(x, y, alt, velocity=(0.0, 0.0, 0.0)))
                if d.telemetry().speed <= self.cfg["fleet"]["arrive_speed_mps"]:
                    self.set_state("waiting_home", x=round(x, 2), y=round(y, 2))
                    return
            elif now >= next_tick:
                x, y, vx, vy, ax, ay, _i, _c = self.route.ref(tau)
                self.step(self.gov.send(x, y, alt, velocity=(vx, vy, 0.0),
                                        acceleration=(ax, ay, 0.0)))
                next_tick += tick
                if next_tick < now:
                    next_tick = now + tick
            if self.fake_reports and not stopping and now >= next_report:
                n_reports += 1
                self.new_fake_report(n_reports, now)
                next_report += self.report_every
            self.resend_reports(now)
            time.sleep(self.cfg["fleet"]["poll_wall_s"])

    # ----- fake reports (T5 only) ---------------------------------------------------
    def new_fake_report(self, rid, now):
        t = self.drone.telemetry()
        payload = {"id": rid, "x": t.x, "y": t.y, "detect_t": now, "drone": self.name,
                   "detect_gps_s": self.drone.gps_time_now(), "fake": True,
                   "image": noise_png(self.image_bytes)}            # dummy ~15 kB image
        self.pending[rid] = [payload, None, 0]
        self.resend_reports(now)

    def resend_reports(self, now):
        for rid in list(self.pending):
            if rid in self.reported:
                del self.pending[rid]
                continue
            payload, last, sends = self.pending[rid]
            if last is None or now - last >= self.acfg["report_resend_s"]:
                size = self.cfg["radio"]["size_bytes"]["POI_REPORT_FIELDS"] + len(payload["image"])
                msg_id = self.send_report(payload, size)
                self.pending[rid] = [payload, now, sends + 1]
                self.log.event(now, "report_sent", node=self.name, report_id=rid, msg_id=msg_id,
                               send=sends + 1, gps_node=self.name)


def noise_png(nbytes):
    """A grey random-noise PNG of about nbytes (T5b: so the control panel can show the
    fake report's image). Random pixels do not compress, so the file is about the size
    of its pixels. Standard library only."""
    import struct
    import zlib
    side = max(1, int((nbytes / 3) ** 0.5))
    raw = b"".join(b"\x00" + os.urandom(side * 3) for _ in range(side))   # filter 0 + RGB row

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", side, side, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 1)) + chunk(b"IEND", b""))

