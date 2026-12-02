"""
relay.py - a relay drone in the chain from the GCS to the line (task T5; SPEC 4.4, 9).

Relay k of n sits at fraction k/(n+1) of the way from the GCS antenna to the WESTMOST
surveyor, at the work altitude. It learns where that surveyor is ONLY from the
surveyor's heartbeats (the neighbour table, dead-reckoned), never from fleet.py:

  * heartbeat younger than stale_after_s (1 s): use it (position moved forward by
    velocity x age, and that velocity as feed-forward);
  * otherwise, after START: the shared line schedule (every agent can compute it);
  * before START: the planned rest point of the line (y = 0).

RECALL: the line stops at the next turn point; the relay keeps following until then,
then holds still at its last target ("waiting_home").
"""

import time

from mission.agents.drone import HEADING, DroneAgent
from mission.planner import relay_points
from mission.sweep import line_route


class Relay(DroneAgent):

    def __init__(self, name, stack, plan, cfg, log, drone):
        super().__init__(name, stack, plan, cfg, log, drone)
        self.k = self.index + 1                         # 1 = nearest the GCS
        self.frac = self.k / (plan.n_relays + 1)
        self.near_x = plan.lane_x[0]
        self.near_route = line_route(self.near_x, plan.y_turn, *plan.route_args)
        self.source_counts = {"heartbeat": 0, "schedule": 0, "plan": 0}

    def rest_point(self):
        x, y, _z = relay_points(self.plan.gcs_xyz, (self.near_x, 0.0), self.plan.n_relays,
                                self.plan.alt)[self.index]
        return x, y

    def near_estimate(self, now):
        """(x, y, vx, vy, source) of the westmost surveyor, from what we know."""
        est = self.table.estimate(self.plan.westmost, now)
        if est is not None and not est[7]:
            return est[0], est[1], est[3], est[4], "heartbeat"
        if self.t0 is not None and now >= self.t0:
            x, y, vx, vy, *_ = self.near_route.ref(now - self.t0)
            return x, y, vx, vy, "schedule"
        return self.near_x, 0.0, 0.0, 0.0, "plan"

    def on_station(self):
        d, alt = self.drone, self.plan.alt
        gx, gy, _gz = self.plan.gcs_xyz
        tick = 1.0 / d.motion.rate_hz
        next_tick = self.clock()
        stopping = False
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            if self.t0 is not None and now >= self.t0 and self.state == "on_station":
                self.set_state("sweeping")
            if self.stop_after is not None and not stopping:
                stopping = True
                self.set_state("stopping")
            if stopping and now - self.t0 >= self.stop_tau(self.near_route) + 1.0:
                # The line is at rest at a turn point: hold still where we are now.
                if d.telemetry().speed <= self.cfg["fleet"]["arrive_speed_mps"]:
                    self.set_state("waiting_home", sources=dict(self.source_counts))
                    return
            if now >= next_tick:
                px, py, pvx, pvy, src = self.near_estimate(now)
                self.source_counts[src] += 1
                tx, ty = gx + self.frac * (px - gx), gy + self.frac * (py - gy)
                self.step(self.gov.send(tx, ty, alt, velocity=(self.frac * pvx, self.frac * pvy, 0.0)))
                next_tick += tick
                if next_tick < now:
                    next_tick = now + tick
            time.sleep(self.cfg["fleet"]["poll_wall_s"])
