"""
base.py - what every agent (each drone and the GCS) has in common (task T5).

  * FormationPlan   the plan computed ONCE at start from the manifest, test/params.yaml
                    and mission.yaml. Every agent gets the same copy (SPEC 5, "the plan
                    computed at start" is allowed knowledge).
  * NeighbourTable  decision D21: what this agent knows about every other node, ONLY
                    from heartbeats the radio delivered: last position, velocity, the
                    sender's clock at sending, and from that the age. A position is
                    "dead-reckoned": last position + velocity x age. Older than
                    stale_after_s (1 s) -> stale.
  * Agent           the heartbeat (flooded at 5 Hz of sim time, D21) and message intake.

Honest autonomy (SPEC 5, CLAUDE.md rule 12): an agent uses its own telemetry (drone
agents: their own Drone handle), messages from its NodeStack, and the plan. Nothing else.
"""

import math
import queue
import threading
import time
from dataclasses import dataclass, field

from mission.radio import GCS

# Drone states sent in heartbeats (and logged in telemetry.csv).
ON_STATION_STATES = ("on_station", "sweeping", "stopping", "waiting_home")
# The formation is complete from START on (SPEC 6 launches the far surveyors FIRST and
# the relays LAST, so before START the line cannot always reach the GCS yet).
FORMED_STATES = ("sweeping", "stopping", "waiting_home")


@dataclass
class FormationPlan:
    """The fixed formation for this run (computed by the runner; same for every agent)."""
    gcs_xyz: tuple                  # GCS antenna position (ENU)
    alt: float                      # work altitude
    out_alt: float                  # outbound transit altitude
    back_alt: float                 # return transit altitude
    y_turn: float                   # the line sweeps between -y_turn and +y_turn
    roles: dict                     # drone name -> ("surveyor", lane index) / ("relay", k)
    lane_x: dict                    # surveyor lane index -> x (0 = westmost)
    n_relays: int
    pads: dict                      # drone name -> (x, y) of its own pad (manifest)
    chain: list                     # node names from the line's far end to the GCS
    launch_order: list              # far-east surveyor first, relays last (SPEC 6)
    home_order: list                # far end first, so the chain stays up longest
    route_args: tuple               # (passes, speed, accel, smoothing) for sweep.line_route
    hold_offset_x: float            # holding point east of each pad (for landing)
    land_from_m: float              # straight descent to this height, then LAND
    apron_clear_m: float            # apron lock released this far from the pad

    def name_of(self, role, index):
        for n, r in self.roles.items():
            if r == (role, index):
                return n
        return None

    @property
    def westmost(self):
        return self.name_of("surveyor", 0)

    def holding_point(self, name):
        px, py = self.pads[name]
        return px + self.hold_offset_x, py


@dataclass
class Entry:
    """One row of a neighbour table."""
    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    sent_t: float                   # sender's common clock when it sent the heartbeat
    recv_t: float                   # our common clock when it arrived
    role: str = ""
    slot: object = None
    state: str = ""
    seq: int = 0
    extra: dict = field(default_factory=dict)


class NeighbourTable:
    """Decision D21: every node's last heartbeat, with dead-reckoning and staleness."""

    def __init__(self, stale_after_s):
        self.stale_after_s = stale_after_s
        self._lock = threading.Lock()
        self._rows = {}

    def update(self, name, hb, now):
        with self._lock:
            old = self._rows.get(name)
            if old is not None and hb["seq"] <= old.seq:
                return                      # an older heartbeat arrived late: ignore
            (x, y, z), (vx, vy, vz) = hb["pos"], hb["vel"]
            self._rows[name] = Entry(x, y, z, vx, vy, vz, hb["clock"], now, hb["role"], hb["slot"],
                                     hb["state"], hb["seq"], hb.get("extra", {}))

    def get(self, name):
        with self._lock:
            return self._rows.get(name)

    def names(self):
        with self._lock:
            return list(self._rows)

    def estimate(self, name, now):
        """(x, y, z, vx, vy, vz, age_s, stale) dead-reckoned to `now`, or None if never heard."""
        e = self.get(name)
        if e is None:
            return None
        age = now - e.sent_t
        dt = max(0.0, age)
        return (e.x + e.vx * dt, e.y + e.vy * dt, e.z + e.vz * dt, e.vx, e.vy, e.vz, age,
                age > self.stale_after_s)


class Agent:
    """Base class: heartbeat flooding, table and inbox. Subclasses fill in run()."""

    role = "?"

    def __init__(self, name, stack, plan, cfg, clock, log):
        """stack: this node's radio NodeStack; plan: FormationPlan; cfg: mission.yaml;
        clock(): THIS agent's common clock; log: logs.RunLog."""
        self.name, self.stack, self.plan, self.cfg = name, stack, plan, cfg
        self.acfg = cfg["agents"]
        self.clock, self.log = clock, log
        self.table = NeighbourTable(self.acfg["stale_after_s"])
        self.inbox = queue.Queue()
        self.state = "ground"
        self.stop_event = threading.Event()
        self._hb_seq = 0
        self.extra = {}                    # extra heartbeat fields (subclasses)
        stack.on_message = self._on_message
        stack.position_of = self.position_of

    # ----- what this agent knows ----------------------------------------------
    def own_position(self):
        raise NotImplementedError

    def own_velocity(self):
        return (0.0, 0.0, 0.0)

    def position_of(self, name):
        """Used by our radio stack for greedy routing: own position, the GCS from the
        plan, others from the table (dead-reckoned)."""
        if name == self.name:
            return self.own_position()
        if name == GCS:
            return self.plan.gcs_xyz
        now = self.clock()
        est = self.table.estimate(name, now) if now is not None else None
        return est[:3] if est else None

    # ----- radio ----------------------------------------------------------------
    def _on_message(self, msg, t):
        """Runs inside the radio tick: keep it short."""
        if msg.type == "HEARTBEAT":
            now = self.clock()
            self.table.update(msg.src, msg.payload, now if now is not None else t)
        else:
            self.inbox.put(msg)

    def heartbeat_payload(self):
        self._hb_seq += 1
        return {"id": self.name, "role": self.role, "slot": self.plan.roles.get(self.name, (self.role, 0))[1],
                "pos": tuple(self.own_position()), "vel": tuple(self.own_velocity()),
                "battery": None,             # battery model comes in T7
                "state": self.state, "seq": self._hb_seq, "clock": self.clock(),
                "extra": dict(list(self.extra.items()))}      # (T12-23: a copy that tolerates a writer)

    def _heartbeat_loop(self):
        period = 1.0 / self.acfg["heartbeat_hz"]
        next_t = None
        while not self.stop_event.is_set():
            now = self.clock()
            if now is not None and (next_t is None or now >= next_t):
                try:
                    pos = self.own_position()
                    if pos is not None and not any(math.isnan(c) for c in pos):
                        self.stack.flood("HEARTBEAT", self.heartbeat_payload(), self.cfg["radio"]["size_bytes"]["HEARTBEAT"])
                except Exception as exc:          # T12-23: one bad heartbeat must not end them all
                    # (1 km dry run 7b0762d5 seed 1: a drone went silent for good right after landing,
                    # was declared lost and missed sortie 2; most likely dict(self.extra) racing the
                    # agent thread, "dictionary changed size during iteration")
                    if not getattr(self, "_hb_error_logged", False):
                        self._hb_error_logged = True
                        self.log.event(now, "heartbeat_error", node=self.name, error=repr(exc))
                next_t = now + period if next_t is None or now - next_t > period else next_t + period
            time.sleep(0.01)

    def set_state(self, state, **info):
        if state != self.state:
            self.state = state
            self.log.event(self.clock(), "state", node=self.name, state=state, **info)

    # ----- threads ---------------------------------------------------------------
    def start(self):
        self._threads = [threading.Thread(target=self._heartbeat_loop, name=f"hb-{self.name}", daemon=True),
                         threading.Thread(target=self._run_safe, name=f"agent-{self.name}", daemon=True)]
        for th in self._threads:
            th.start()

    def _run_safe(self):
        try:
            self.run()
        except Exception as exc:          # log it; the runner sees state "failed"
            self.log.event(self.clock(), "agent_failed", node=self.name, error=repr(exc))
            self.set_state("failed", error=repr(exc))

    def run(self):
        raise NotImplementedError

    def sleep_sim(self, seconds):
        """Wait `seconds` of SIMULATED time (polling the wall clock in small steps)."""
        end = self.clock() + seconds
        while self.clock() < end and not self.stop_event.is_set():
            time.sleep(0.02)

    def messages(self):
        """Every message waiting in the inbox (does not block)."""
        out = []
        while True:
            try:
                out.append(self.inbox.get_nowait())
            except queue.Empty:
                return out
