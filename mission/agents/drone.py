"""
drone.py - what every DRONE agent does, whatever its role (task T5; SPEC 6 steps 3-5, 7).

  1. Wait on the pad until the GCS grants "launch" (the apron lock: one drone at a time).
  2. GUIDED, arm, take off straight up to 45 m, camera down, fly at 45 m to the slot
     on our own route (fleet.fly_to), descend to 20 m. State "on_station".
  3. On station: the subclass (surveyor.py / relay.py) holds or sweeps until RECALL,
     then brings the drone to rest on its route. State "waiting_home".
  4. Wait for the GCS's "home" grant: climb to 70 m where it is, fly at 70 m to its
     holding point (east of its own pad), state "holding".
  5. Wait for the "land" grant (apron free): fly to its own pad at 70 m, descend
     straight down to land_from_m, switch to LAND, wait until disarmed. State "landed".

The drone learns grants, START and RECALL ONLY from radio messages (COMMAND floods from
the GCS). Its own flying uses only its own Drone handle.
"""

import time

from mission.agents.base import Agent
from mission.fleet import SpeedGovernor
from mission.radio import GCS

HEADING = 0.0      # every drone faces north (SPEC 4.1)


class DroneAgent(Agent):

    def __init__(self, name, stack, plan, cfg, log, drone):
        super().__init__(name, stack, plan, cfg, drone.common_time, log)
        self.drone = drone
        # D28 c (T6c): every target this agent sends goes through the speed governor.
        self.gov = SpeedGovernor.from_config(drone, drone.common_time, cfg)
        self.role, self.index = plan.roles[name]
        self.grants = set()            # "launch", "home", "land" granted to us
        self.t0 = None                 # START time (common clock)
        self.stop_after = None         # RECALL: stop at the first turn after this time
        self.reported = set()          # ids on the GCS's last REPORTED_LIST

    # ----- own telemetry -------------------------------------------------------
    def own_position(self):
        t = self.drone.telemetry()
        return (t.x, t.y, t.z)

    def own_velocity(self):
        t = self.drone.telemetry()
        return (t.vx, t.vy, t.vz)

    # ----- messages ------------------------------------------------------------
    def poll(self):
        """Handle every waiting message (COMMAND floods and the GCS's reported list)."""
        for msg in self.messages():
            p = msg.payload
            if msg.type == "REPORTED_LIST":
                self.reported = set(p["ids"])
            elif msg.type == "COMMAND":
                if p["cmd"] == "GRANT" and p["to"] == self.name and p["what"] not in self.grants:
                    self.grants.add(p["what"])
                    self.log.event(self.clock(), "grant_received", node=self.name, what=p["what"])
                elif p["cmd"] == "START" and self.t0 is None:
                    self.t0 = p["t0"]
                    self.log.event(self.clock(), "start_received", node=self.name, t0=p["t0"])
                elif p["cmd"] == "RECALL" and self.stop_after is None:
                    self.stop_after = p["stop_after_t"]
                    self.log.event(self.clock(), "recall_received", node=self.name,
                                   stop_after_t=p["stop_after_t"])

    def wait_for(self, condition, what):
        """Wait (handling messages) until condition() is true. No timeout: the runner
        has the overall time limit."""
        while not self.stop_event.is_set():
            self.poll()
            if condition():
                return
            time.sleep(0.05)
        raise RuntimeError(f"stopped while waiting for {what}")

    def step(self, result):
        """Check a flight-library result; stop this agent's script if it failed."""
        if not result:
            raise RuntimeError(result.reason)
        return result

    # ----- the script ------------------------------------------------------------
    def rest_point(self):
        """Where this drone's slot is while the line is at rest on y = 0 (before START)."""
        raise NotImplementedError

    def on_station(self):
        """Subclass: hold / sweep until RECALL, end at rest. Returns when done."""
        raise NotImplementedError

    def run(self):
        d, plan = self.drone, self.plan
        self.wait_for(lambda: "launch" in self.grants, "launch grant")
        self.set_state("taking_off")
        self.step(d.set_guided())
        self.step(d.arm())
        self.log.event(self.clock(), "takeoff", node=self.name, gps_node=self.name)
        self.step(d.takeoff(plan.out_alt))
        self.step(d.point_camera_down())
        self.set_state("outbound")
        x, y = self.rest_point()
        self.step(d.fly_to(x, y, plan.out_alt, HEADING))
        self.set_state("descending")
        self.step(d.change_altitude(plan.alt, HEADING))
        self.set_state("on_station")

        self.on_station()                       # ends in state "waiting_home", at rest

        self.wait_for(lambda: "home" in self.grants, "home grant")
        self.set_state("climbing")
        self.step(d.change_altitude(plan.back_alt, HEADING))
        self.set_state("returning")
        hx, hy = plan.holding_point(self.name)
        self.step(d.fly_to(hx, hy, plan.back_alt, HEADING))
        self.set_state("holding")
        self.wait_for(lambda: "land" in self.grants, "land grant")
        self.set_state("to_pad")
        px, py = plan.pads[self.name]
        self.step(d.fly_to(px, py, plan.back_alt, HEADING,
                           tolerance_m=self.cfg["fleet"]["land_align_tolerance_m"]))
        self.set_state("landing")
        self.step(d.change_altitude(plan.land_from_m, HEADING))
        self.step(d.set_mode("LAND"))
        self.step(d.wait_disarmed())
        self.log.event(self.clock(), "landed", node=self.name, gps_node=self.name)
        self.set_state("landed")
        # Keep heart-beating on the ground (ground drones are radio nodes too, SPEC 8.1).
        while not self.stop_event.is_set():
            self.poll()
            time.sleep(0.2)

    # ----- helpers for subclasses -------------------------------------------------
    def stop_tau(self, route):
        """Route time at which to stop after RECALL: the first segment boundary (the
        line is at rest at a turn point there) at or after stop_after. Every agent
        computes the same value from the same plan and START time."""
        if self.stop_after is None:
            return route.duration
        after = self.stop_after - self.t0
        later = [s for s in route.starts if s >= after]
        return later[0] if later else route.duration

    def send_report(self, payload, size):
        return self.stack.send("POI_REPORT", GCS, payload, size)
