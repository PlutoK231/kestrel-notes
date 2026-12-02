"""
sortie.py - the drone agents of task T7r2: the two-sortie mission inside the corridor
geofence (D46-D51). They extend the T6 agents (mission/agents/flight.py); the GCS is in
mission/agents/sortie_gcs.py.

Honest autonomy (CLAUDE.md rule 12): each agent uses its own telemetry, the plan, and
messages the radio delivered (heartbeats in its D21 table, GCS commands). What it knows of
role changes (a spare replacing a lost relay) and losses also comes only from GCS commands.

One drone's life (repeated for every sortie the GCS launches):
  1. On its pad ("ground", later "ready") until the GCS's GRANT launch for the NEXT sortie.
  2. Take-off column clear -> arm -> climb straight up to 45 m.
  3. Out (task 2.4): sideways to its transit track (y = +-12 m), along it at 45 m to above
     its slot's x, straight down to 20 m, sideways to the slot. A replacement relay instead
     flies along the track and the relay chain's path at 45 m to above its slot, says
     "joining", waits until the others have made room, and comes down (D50).
  4. Work: surveyors sweep the shared line schedule; relays hold their D50 place, computed
     from the shared schedule (the line's west end) and the relays they hear (a relay
     silent for suspect_s is left out at once: "act on suspicion", D50).
  5. RECALL: stop at the line's next turn, wait ("waiting_home") for GO HOME (trickle, D32).
  6. Home (task 2.4, D51): climb to 45 m, fly back along the line and the chain path, stop at
     the pad gate (x = gate_x) until no pad within 24 m is in use, fly to above the home pad
     (D51 re-homing: columns 1, 2, 5, 6), descend, LAND.
  7. Battery swap on the pad (swap_s, a new pack id, logged), then "ready".
"""

import math
import time

from mission.agents.flight import GiveWay, MissionDrone, MissionSurveyor
from mission.chain import length, point_at
from mission.mission_plan import _project, home_route, out_route
from mission.pads import can_pair, track_y
from mission.planner import PlanError
from mission.radio import GCS
from mission.sweep import LineSchedule, PassResync

# States in which a relay holds its place on the chain (counted by the other relays).
CHAIN_STATES = ("on_station", "sweeping", "stopping", "waiting_home", "joining")
# States of a drone still on its way out before START (counted while the line forms).
LAUNCH_STATES = ("ground", "ready", "taking_off", "outbound", "descending")
# A pad is in use (D51) while a drone on it takes off, or comes down onto it.
PAD_BUSY_STATES = ("taking_off", "pad_approach", "landing")
AIRBORNE_STATES = ("taking_off", "outbound", "descending", "on_station", "sweeping", "stopping",
                   "waiting_home", "climbing", "to_pad", "at_gate", "pad_approach", "giving_way",
                   "landing", "joining", "merge_wait")


class SortieMixin:
    """T7r2 behaviour shared by surveyors and relays (mixed in before MissionDrone)."""

    def t7_init(self):
        plan = self.plan
        self.k = 0                                 # the sortie being flown (0: none yet)
        self.launch_grant = None                   # the GRANT launch for the next sortie
        self.pad = tuple(plan.pad_for(self.name, 1))           # where we are parked now
        self.home_pad = tuple(plan.home_pads.get(self.name, self.pad))
        self.lost = set()                          # drones the GCS confirmed lost (LOST)
        self.replaced = {}                         # lost relay -> its replacement (GRANT)
        self.relay_names = {k: n for n, k in plan.relay_keys.items()}   # relay key -> name
        self.turns = {}                            # TURNS proposals held: num -> y
        self.turns_applied = set()
        self.flown_s, self._air_since = 0.0, None  # battery model: air time on this pack
        self.packs = [self.pack_id(1)]
        self.mission_over = False
        self.replacing = None
        self.gate_waits = 0
        self.extra["pad"] = list(self.home_pad)
        self.extra["sortie"] = 0

    team = None                                   # the team log (LOGGING.md), set by the runner

    def set_state(self, state, **info):
        changed = state != self.state
        super().set_state(state, **info)
        if changed and self.team is not None:
            task = f"sortie {self.k}, {self.role}" + (f" {self.index}" if self.index is not None else "")
            self.team.state(self.clock(), self.name, state, task=task)

    def send_report(self, payload, size):
        msg_id = super().send_report(payload, size)
        if self.team is not None:
            self.team.comms(self.clock(), self.name, "GCS", "POI_REPORT",
                            {"id": payload["id"], "x": payload["x"], "y": payload["y"], "msg_id": msg_id,
                             "bytes": size, "pose": payload.get("pose"), "confidence": payload.get("confidence")})
        return msg_id

    # ----- identity, battery ------------------------------------------------------------
    def pack_id(self, n):
        return f"{self.name.rsplit('_', 1)[-1]}-{n}"

    def battery_pct(self):
        """A simple battery model (D48 d): 100 % on a fresh pack, falling linearly with time
        in the air to 0 % after T_MAX_BATTERY minutes."""
        air = self.flown_s + (self.clock() - self._air_since if self._air_since is not None else 0.0)
        return max(0.0, 100.0 * (1.0 - air / (self.params["T_MAX_BATTERY"] * 60.0)))

    def _battery_tick(self):
        t = self.drone.telemetry()
        now = self.clock()
        air = t.armed and t.z > self.fcfg["airborne_above_m"]
        if air and self._air_since is None:
            self._air_since = now
        elif not air and self._air_since is not None:
            self.flown_s += now - self._air_since
            self._air_since = None

    def heartbeat_payload(self):
        hb = super().heartbeat_payload()
        hb["role"] = self.role
        hb["slot"] = self.index
        hb["battery"] = round(self.battery_pct(), 1)
        return hb

    # ----- messages ----------------------------------------------------------------------
    def poll(self):
        """Every message waiting (T7r2: commands carry the sortie number; old repeats of an
        earlier sortie are ignored), then our own report re-sends and the battery."""
        for msg in self.messages():
            p = msg.payload
            if msg.type == "REPORTED_LIST":
                self.reported = set(p["ids"])
                continue
            if msg.type != "COMMAND":
                continue
            c = p["cmd"]
            if c == "DOWN":                        # T12-30: the GCS's list of drones on their pads
                if p.get("v", 0) > getattr(self, "down_version", -1):
                    self.down_version, self.down = p.get("v", 0), set(p.get("names") or ())
                continue
            if c in ("LOST", "FOUND") and p.get("v", 0) < getattr(self, "lost_version", 0):
                continue                          # older than the list we hold (decision 81)
            if c in ("LOST", "FOUND") and "v" in p:
                self.lost_version = p["v"]
            if c == "FOUND":
                if p["name"] in self.lost:
                    self.lost.discard(p["name"])
                    self.log.event(self.clock(), "found_received", node=self.name, found=p["name"])
                continue
            if c == "LOST":
                if p["name"] == self.name:
                    continue                      # we are alive: the GCS will hear us again
                if p["name"] not in self.lost:
                    self.lost.add(p["name"])
                    self.log.event(self.clock(), "lost_received", node=self.name, lost=p["name"])
                continue
            if c == "MISSION_DONE":
                self.mission_over = True
                continue
            if c == "TURNS":
                self.turns[p["num"]] = p["y"]
                self.extra["turns"] = max(self.turns)
                continue
            if c == "TURNS_GO":
                self.apply_turns(p)
                continue
            if c == "SPEED":
                self.on_speed(p)
                continue
            k = p.get("sortie")
            if c == "GRANT" and p["what"] == "launch":
                rep = p.get("replace")
                if rep:                                     # everyone learns the role change
                    self.replaced[rep["for"]] = p["to"][0]
                    self.relay_names[rep["key"]] = p["to"][0]
                if self.name in p["to"] and k is not None and k > self.k and self.launch_grant is None:
                    self.launch_grant = p
                    self.log.event(self.clock(), "grant_received", node=self.name, what="launch", sortie=k)
                continue
            if k != self.k:
                continue
            if c == "GRANT" and self.name in p["to"] and p["what"] not in self.grants:
                self.grants.add(p["what"])
                self.log.event(self.clock(), "grant_received", node=self.name, what=p["what"], sortie=k)
            elif c == "START" and (self.t0 is None or (p["t0"] > self.t0 + 1e-6 and self.clock() < self.t0)):
                # The first START, or a POSTPONED one (a later t0) while we have not started
                # yet (decision 69). The heartbeat carries the t0 we have: the GCS's check.
                postponed = self.t0 is not None
                self.t0 = p["t0"]
                self.extra["t0"] = p["t0"]
                self.log.event(self.clock(), "start_received", node=self.name, t0=p["t0"], sortie=k,
                               postponed=postponed)
            elif c == "RECALL" and self.stop_after is None:
                self.stop_after = p["stop_after_t"]
                self.extra["recall"] = p["stop_after_t"]
                self.log.event(self.clock(), "recall_received", node=self.name, stop_after_t=p["stop_after_t"],
                               sortie=k)
        self.gossip_commands()
        if hasattr(self, "resend_reports"):
            self.resend_reports(self.clock())
        self._battery_tick()

    def gossip_commands(self):
        """Decision 77: START and RECALL also travel in every drone's heartbeat (extra "t0",
        "recall", with the sortie number): a drone that missed the GCS's floods takes them
        from a neighbour's heartbeat of THIS sortie. T7r2 dry run, 20 % packet loss: the
        RECALL floods (one a second) crossed the line of surveyors - a single path, 6 hops,
        ~26 % per flood - to the east end not once in 13 s; the three east surveyors swept
        on alone, out of contact, and heard it 104 s later."""
        if not hasattr(self, "table"):
            return
        self.sync_lost()
        if getattr(self, "k", None) is None:
            return
        for n in self.table.names():
            e = self.table.get(n)
            x = e.extra if e is not None else None
            if not x or x.get("sortie") != self.k:
                continue
            if self.t0 is None and x.get("t0") is not None:
                self.t0 = x["t0"]
                self.extra["t0"] = x["t0"]
                self.log.event(self.clock(), "start_received", node=self.name, t0=x["t0"], sortie=self.k,
                               via=n)
            if self.stop_after is None and x.get("recall") is not None and self.t0 is not None:
                self.stop_after = x["recall"]
                self.extra["recall"] = x["recall"]
                self.log.event(self.clock(), "recall_received", node=self.name, stop_after_t=x["recall"],
                               sortie=self.k, via=n)

    def sync_lost(self):
        """Decision 81: adopt the GCS's versioned LOST list (from its heartbeat, or passed on in
        any drone's) when its version is at least ours and it differs; pass it on ourselves.
        T7r2 dry run, 20 % loss: surveyors had missed FOUND messages (sent once) and still
        counted 2-3 drones lost that the GCS had found again; before START their lanes come
        from that count, three surveyors chose the same working point and blocked each other
        until the time limit."""
        best = None
        for n in self.table.names():
            e = self.table.get(n)
            x = e.extra.get("lost") if e is not None and e.extra else None
            if x and (best is None or x[0] > best[0]):
                best = x
        if best is None or best[0] < getattr(self, "lost_version", 0):
            return
        new = set(best[1]) - {self.name}
        if best[0] > getattr(self, "lost_version", 0) or new != self.lost:
            for n in sorted(new - self.lost):
                self.log.event(self.clock(), "lost_received", node=self.name, lost=n, via="list")
            for n in sorted(self.lost - new):
                self.log.event(self.clock(), "found_received", node=self.name, found=n, via="list")
            self.lost = new
        self.lost_version = best[0]
        self.extra["lost"] = [best[0], sorted(best[1])]

    def apply_turns(self, p):
        """TURNS_GO (D50, two relays lost): every agent changes its copy of the line schedule
        from the same segment on (the GCS sends it only once every surveyor holds the
        proposal, so every schedule stays the same)."""
        if p["num"] in self.turns_applied or p.get("sortie") != self.k:
            return
        self.turns_applied.add(p["num"])
        for sched in (getattr(self, "route", None), getattr(self, "near_route", None)):
            if sched is not None:
                sched.set_turn_y(p["from_seg"], p["y"], cut=p.get("cut", False))   # decision 100
        self.log.event(self.clock(), "turns_applied", node=self.name, num=p["num"], y=p["y"],
                       from_seg=p["from_seg"])

    # ----- what we know of the others ------------------------------------------------------
    def others(self, now, with_velocity=False):
        """Every other drone as WE know it (D21 table), for the safety hold and following.
        T7r2 changes to MissionDrone.others:
          * drones the GCS confirmed lost are left out (a crashed drone is no longer in the
            air; its last heard position must not block the chain, D50);
          * a late heartbeat (older than stale_after_s) is dead-reckoned with its velocity up
            to dead_reckon_max_s, and only beyond that taken as stopped (where it would be
            then). T6 took every stale drone as standing still at once: in the T7r2 dry runs
            a radio slow-down then made a sweeping surveyor 'close' on a relay at 9 m/s and
            hold at 41 m, and the line went stop-and-go."""
        cap = self.mcfg.get("dead_reckon_max_s", 2.0)
        out = {}
        for n in self.table.names():
            if n in (self.name, GCS) or self.gone(n, now):
                continue
            e = self.table.get(n)
            age = max(0.0, now - e.sent_t)
            if age <= cap:
                out[n] = (e.x + e.vx * age, e.y + e.vy * age, e.z + e.vz * age, e.vx, e.vy, e.vz)
            else:
                sched = self.scheduled_surveyor(e, now) or self.silent_relay_place(n, e, now)
                if sched is not None:
                    out[n] = sched
                else:
                    out[n] = (e.x + e.vx * cap, e.y + e.vy * cap, e.z + e.vz * cap, 0.0, 0.0, 0.0)
        if with_velocity and getattr(self, "_guard_intent", None) is not None:
            out = self.cpa_filter(out)
        return out if with_velocity else {n: v[:3] for n, v in out.items()}

    def silent_relay_place(self, n, e, now):
        """Where a silent relay is for the safety hold (decision 94). None here (surveyors):
        the last heard position, as before. SortieRelay overrides it."""
        return None

    def scheduled_surveyor(self, e, now):
        """A SWEEPING surveyor we have not heard for longer than dead_reckon_max_s, that was ON
        the shared line schedule when last heard (within relay_follow_dev_m): it is where the
        schedule puts it now (its own lane x, the schedule's y and velocity) - every agent has
        the same schedule (START time, turn rows). Otherwise None (a held-up surveyor stays at
        its last known position). T7r2 dry run (relay 3 killed at the start of sortie 2): with
        the chain still split, relay 2 had not heard the west surveyor for 8 s, held on its
        last position (47 m away; really 127 m) and never closed the gap: hop 146 m."""
        if e.state != "sweeping" or self.t0 is None or getattr(e, "role", None) not in (None, "surveyor"):
            return None
        route = getattr(self, "near_route", None) or getattr(self, "route", None)
        if route is None:
            return None
        try:
            end = self.stop_tau(route)
            tau_then = min(max(0.0, e.sent_t - self.t0), end)
            tau_now = min(max(0.0, now - self.t0), end)
            _x, y_then, *_r = route.ref(tau_then)
            _x, y_now, _vx, vy_now, *_r = route.ref(tau_now)
        except Exception:                                # never let the estimate break the hold
            return None
        if abs(e.y - y_then) > self.mcfg.get("relay_follow_dev_m", 8.0):
            return None
        if tau_now >= end:
            vy_now = 0.0
        return (e.x, y_now, e.z, 0.0, vy_now, 0.0)

    def gone(self, n, now):
        """A drone the GCS confirmed LOST AND that we have not heard for dead_reckon_max_s. A
        LOST drone that is still heard stays an obstacle and stays counted (the GCS can be
        wrong while the chain is broken; T7r2 dry runs: dropping a heard drone gave 19.9 m)."""
        if n not in self.lost:
            return False
        e = self.table.get(n)
        return e is None or now - e.recv_t > self.mcfg.get("dead_reckon_max_s", 2.0)

    def silent_for(self, e, now):
        """Decision 95: how long table entry e has been silent, on OUR OWN clock: the newest
        ARRIVAL from any other node minus e's arrival (never more than now - e's arrival).
        Arrival times are stamped by us, so a skew between the drones' clocks cannot make a
        live drone look silent (T7r2 camera mission B: clocks 1.9 s apart after a bad offset
        measurement; with the senders' stamps two relays counted two live relays as failed
        for the whole sortie). Like heard_since: if every arrival stops at once (our own
        reception, or a stall of this computer) nobody becomes silent."""
        newest = max((self.table.get(n).recv_t for n in self.table.names() if n != self.name),
                     default=e.recv_t)
        return min(now, newest) - e.recv_t

    def heard_since(self, t_last, now):
        """How long the radio has demonstrably worked since t_last: the newest heartbeat from
        ANY other node minus t_last (never more than now - t_last). If every heartbeat stops at
        once (our own reception, or a stall of this computer) nobody becomes suspect."""
        newest = max((self.table.get(n).sent_t for n in self.table.names() if n != self.name), default=t_last)
        return min(now, newest) - t_last

    def suspected(self, chain, now, ok_states, silent_s=None):
        """Names in `chain` (an ordered list of node names; self and GCS may be in it) that we
        suspect have failed (D50 "act on suspicion"): silent for relay_suspect_s (measured
        against the others, heard_since) AND at least one chain neighbour is heard (we
        ourselves count as heard). A silent run of several members (the chain is broken next to
        them) is NOT suspected except at its ends: with one relay dead at a turn, both halves
        of the split chain suspect exactly that relay and re-space, which heals the chain
        (T7r2 dry runs: the old rule made each half drop everything it could not hear)."""
        s = self.mcfg["relay_suspect_s"] if silent_s is None else silent_s

        def heard(n):
            if n == self.name:
                return True
            e = self.table.get(n)
            if e is None:
                return False
            if n != GCS and e.state not in ok_states:
                return False
            return self.silent_for(e, now) <= s

        h = [heard(n) for n in chain]
        out = set()
        for i, n in enumerate(chain):
            if n in (self.name, GCS) or h[i]:
                continue
            if (i > 0 and h[i - 1]) or (i + 1 < len(chain) and h[i + 1]):
                out.add(n)
        return out

    hold_brakes_governor = True                   # decision 76 (flight.py _fly_path_inner)

    def guard(self, intent_vel):
        """The T6 safety hold (MissionDrone.guard), seeing only drones whose PREDICTED closest
        approach comes too near (cpa_filter). T7r2 dry run: the west surveyor, sweeping at
        9.5 m/s, held for a relay 29 m away that it would pass 25 m to the side (the hold rule
        treats every drone we move toward as head-on); the relay then waited for the surveyor
        and both stayed put (a deadlock)."""
        self._guard_intent = intent_vel
        try:
            return MissionDrone.guard(self, intent_vel)
        finally:
            self._guard_intent = None

    def cpa_filter(self, others):
        """Keep the drones that may come closer than R_SAFE + hold_margin_m within our braking
        horizon (both keep their velocities; ours = the faster of real and intended; their
        velocity from the table). Others are passing at a safe distance and cannot need a hold."""
        t = self.drone.telemetry()
        me = (t.x, t.y, t.z)
        vels = [(t.vx, t.vy, t.vz), tuple(self._guard_intent)]
        sp = max(math.sqrt(sum(c * c for c in v)) for v in vels)
        horizon = sp / self.cfg["accel_mps2"] + self.mcfg.get("hold_reaction_s", 0.5) + 2.0
        limit = self.params["R_SAFE"] + self.mcfg["hold_margin_m"]
        keep = {}
        for n, o in others.items():
            d = [o[i] - me[i] for i in range(3)]
            for v in vels:
                w = [o[3 + i] - v[i] for i in range(3)]
                ww = sum(c * c for c in w)
                tc = 0.0 if ww < 1e-9 else max(0.0, min(horizon, -sum(d[i] * w[i] for i in range(3)) / ww))
                if math.sqrt(sum((d[i] + w[i] * tc) ** 2 for i in range(3))) < limit:
                    keep[n] = o
                    break
        return keep

    def follow_cap(self, path, flight):
        """MissionDrone.follow_cap with the sideways limit at most R_SAFE: a drone further
        than R_SAFE to the side cannot come within R_SAFE by our moving along the path (the
        hold still covers anything else). T7r2 dry run with R_SAFE 15: on the short leg that
        runs sideways from the route's end to the gate point, the drone following 21 m
        behind projected 20.7 m to the side (< 22), was taken as 'ahead', and both waited for
        each other until the time limit."""
        from mission.path import follow_speed_cap
        m = self.mcfg
        lat = min(m["follow_lateral_m"], self.params["R_SAFE"])
        fast = bool(getattr(self, "cruise_now", None))          # T12-12: a 14 m/s transit leg
        others = self.others(self.clock(), True)
        if self.mcfg.get("launch_stack"):
            # T12-24: a drone still taking off (climbing under its stacked ceiling, which keeps it
            # R_SAFE + margin from us) is not "ahead on our path". Dry run 7b0762d5: relay 4 at the
            # top waited for surveyor 0 climbing 19 m below it, which waited under relay 4 (87 s)
            others = {n: o for n, o in others.items()
                      if (self.table.get(n) is None or self.table.get(n).state != "taking_off")}
        cap = follow_speed_cap(path, flight.s, self.own_position(), others,
                               self.params["R_SAFE"], self.brake_accel,
                               m.get("follow_margin_transit_m", m["follow_margin_m"]) if fast else m["follow_margin_m"],
                               m.get("follow_reaction_transit_s", m["follow_reaction_s"]) if fast else m["follow_reaction_s"],
                               lat, m["follow_vertical_m"], self.fcfg["airborne_above_m"])
        prev = getattr(self, "_no_overtake_prev", None)
        if prev is not None:
            # T12-7: on the way out, stay at most launch_lead_max_m east of the surveyor of the
            # lane west of ours until it is coming down at its lane (heartbeats, dead-reckoned)
            e = self.table.get(prev)
            # Only while it is on the OTHER side of the line (its track, or still sliding in more than
            # 20 m out): from our lane the hop to it is then ~96-104 m (dry run 7bb9fa0a: 2 s radio
            # gaps at three lanes). On our side the hop is ~85 m. (Capping on every state chained the
            # whole line: the last surveyor crawled for 60 s, dry run 52333ae3.)
            me_y = self.own_position()[1]
            if (e is not None and prev not in self.lost
                    and self.leash_applies(e.state, e.y, me_y)):
                o = self.others(self.clock()).get(prev)
                if o is not None:
                    gap = o[0] + m.get("launch_lead_max_m", 40.0) - self.own_position()[0]
                    lim = math.sqrt(2.0 * self.brake_accel * max(0.0, gap))
                    cap = lim if cap is None else min(cap, lim)
        if getattr(self, "_leg_keepout", False):
            order = self.landing_order()
            i = order.index(self.name) if self.name in order else -1
            pv = order[i - 1] if i > 0 else None
            e = self.table.get(pv) if pv else None
            # T12-39: also while it flies that leg and comes down (its leg = from where it is now
            # to its pad). Failure set c02 seed 1 (7489a3b1): relay 16 left its hold point (T12-38:
            # relay 12 was behind the leg's start), the keep-out ended with "at_gate", 12 flew on
            # along its own route across 16's leg: 19.4 m
            if e is not None and e.state in ("at_gate", "pad_approach", "landing") and (e.extra or {}).get("pad"):
                me = self.own_position()
                x, y, *_ = path.at(min(flight.s + 5.0, path.length))
                lim = self.leg_keepout_cap(me, (x, y, me[2]), (e.x, e.y), tuple(e.extra["pad"][:2]), e.z,
                                           self.params["R_SAFE"] + m.get("launch_stack_margin_m", 4.0),
                                           self.brake_accel)
                cap = lim if cap is None else min(cap, lim)
        return cap

    @staticmethod
    def leash_applies(prev_state, prev_y, me_y):
        """T12-7 / T12-41: on the way out, do we keep within launch_lead_max_m east of the surveyor of
        the lane west of ours? While it is on the OTHER side of the line (its track, or sliding in more
        than 20 m out) - and, T12-41, on ANY side while it is still taking off: it is our radio link
        back (Dev 3, 2ccb5d9a seed 6: surveyor 1 flew out to x -348 while surveyor 0 was still
        climbing from its pad; nearest link 111 m; it was declared LOST and the launch stalled)."""
        if prev_state not in ("taking_off", "outbound", "descending"):
            return False
        other_side = (prev_y > 0) != (me_y > 0) and abs(prev_y) > 20.0
        return other_side or prev_state == "taking_off"

    def landing_order(self):
        """The trickle order as we know it: the plan's, a replacement in its lost relay's place."""
        inv = {dead: new for dead, new in self.replaced.items()}
        return [inv.get(n, n) for n in self.plan.trickle_order if inv.get(n, n) not in self.lost]

    def trickle_rank(self, name):
        order = self.landing_order()
        return order.index(name) if name in order else len(order)

    # ----- the mission loop -----------------------------------------------------------------
    def run(self):
        while not self.stop_event.is_set():
            self.set_state("ground" if self.k == 0 else "ready")
            self.wait_for(lambda: self.launch_grant is not None or self.mission_over, "launch grant")
            if self.launch_grant is None:
                break
            self.begin_sortie(self.launch_grant)
            self.fly_sortie()
            self.swap_battery()
        self._idle()

    def begin_sortie(self, g):
        self.k = g["sortie"]
        self.launch_grant = None
        self.grants = {"launch"}
        self.t0, self.stop_after, self.home = None, None, None
        self.extra["sortie"] = self.k
        self.extra["started"] = False
        self.extra["t0"] = None
        self.extra["recall"] = None
        rep = g.get("replace")
        if rep:
            self.role, self.index = "relay", rep["key"]
            self.home_pad = tuple(rep["pad"])
            self.extra["pad"] = list(self.home_pad)
            self.replacing = rep["for"]
            self.join_mid_sweep = bool(rep.get("mid_sweep", True))
            if rep.get("t0") is not None:         # the sweep is running: its schedule
                self.t0 = rep["t0"]
                self.extra["started"] = True
            self.log.event(self.clock(), "replacement_start", node=self.name, replaces=rep["for"], key=rep["key"])
        else:
            self.replacing = None
        self.reset_sortie()
        if rep and rep.get("turns_go"):
            self.apply_turns(dict(rep["turns_go"], sortie=self.k))

    def reset_sortie(self):
        pass

    def fly_sortie(self):
        self.take_off()
        joined = True
        if self.replacing and self.join_mid_sweep:
            joined = self.join_chain()            # the line is sweeping: join from above
        else:
            self.fly_out()
        if joined:
            self.on_station()                     # ends "waiting_home", at rest
        self.trickle_home()

    def take_off(self):
        d, plan = self.drone, self.plan
        px, py = self.pad
        logged = False
        stack = bool(self.mcfg.get("launch_stack"))
        handoff = float(self.mcfg.get("takeoff_handoff_m", 6.0))
        # T12-2 stacked departures: only the part of the column the autopilot's own take-off flies
        # (up to takeoff_handoff_m) must be clear; above it our own climb runs with the safety hold
        # behind the drone climbing ahead of us. T7r2: the whole column up to the transit height.
        heights = (1.0, handoff) if stack else (5.0, 15.0, 25.0, plan.out_alt)
        while True:                               # take-off column clear (vertical, over our pad)
            c = next((c for c in (self.conflict((px, py, h), quiet=True) for h in heights)
                      if c), None)
            if not c:
                break
            if not logged:
                self.holds += 1
                self.log.event(self.clock(), "safety_hold", node=self.name, other=c[0], distance_m=round(c[1], 2),
                               limit_m=c[2], state="before_takeoff")
                logged = True
            self.wait_tick()
        self.set_state("taking_off", sortie=self.k, pad=list(self.pad))
        self.step(d.set_guided())
        self.step(d.arm())
        self.log.event(self.clock(), "takeoff", node=self.name, gps_node=self.name, sortie=self.k, pad=list(self.pad),
                       pack=self.packs[-1])
        # T11-13: the autopilot's take-off overshoots its height by ~2 m; to a layer near the
        # ceiling (78 m under z_max 80) the take-off stops takeoff_top_guard_m below the ceiling
        # and our own climb (planned slow-down) does the rest, as T9-192 for the in-flight mode
        z_max = float(self.cfg["geofence"]["z_max"])
        guard = float(self.mcfg.get("top_guard_m") or 0.0)
        top = min(plan.out_alt, z_max - guard) if guard else plan.out_alt
        if stack:
            top = min(top, handoff)
        self.step(d.takeoff(top))
        self.step(d.point_camera_down())
        if stack and plan.out_alt > top + 0.5:
            self.stacked_climb(top)
            self.top_pause(plan.out_alt)          # T12-12 (T12 Review 3): near the ceiling
        elif plan.out_alt > top + 0.5:
            self.vertical(plan.out_alt, self.mcfg["climb_mps"])      # (planned slow-down near the ceiling, flight.py)

    def stacked_climb(self, top):
        """T12-2: our climb from the take-off handoff height to the transit height, right behind
        the drones that took off before us. The climb follows a moving CEILING: every airborne
        drone whose position is less than need = R_SAFE + launch_stack_margin_m away sideways
        from our column, and above us, keeps us need away in 3D (our ceiling is its height minus
        sqrt(need^2 - sideways^2)); the transit height is the top. The ceiling is recomputed every
        tick from the neighbour table (dead-reckoned), our target height moves up at
        launch_climb_mps with a planned slow-down (launch_vertical_accel_mps2) to the ceiling, and
        the T6 safety hold still runs on top. 1 km dry runs (T12 a1): climbing straight on, a
        drone came 16 m under the one ahead, which had slowed for the ceiling; and with one fixed
        wait height two drones on neighbouring pads waited 6 m apart."""
        plan, m = self.plan, self.mcfg
        d = self.drone
        rate = m.get("launch_climb_mps", m["climb_mps"])
        acc = m.get("launch_vertical_accel_mps2", 2.0)
        need = self.params["R_SAFE"] + m.get("launch_stack_margin_m", 4.0)
        air = self.fcfg["airborne_above_m"]
        hz = d.motion.rate_hz
        t = d.telemetry()
        x, y, zt = t.x, t.y, t.z                   # our column and our moving target height
        w, last, waited, who = 0.0, self.clock(), 0.0, None
        self.gov.set_vertical_limits(rate, acc)    # (as flight.py's planned vertical moves)
        try:
            self._stacked_loop(plan, m, d, rate, acc, need, air, hz, x, y, zt, w, last, waited, who)
        finally:
            self.gov.reset_limits()

    def _stacked_loop(self, plan, m, d, rate, acc, need, air, hz, x, y, zt, w, last, waited, who):
        """The loop of stacked_climb (see there). Only drones whose column is closer than
        parallel_pad_sep_m count: a pair partner climbing beside us (pads >= that far apart) does
        not (T12 dry run: partners 24 m apart, one 2 m higher, held the other 12 m under it)."""
        pair_m = float(m["parallel_pad_sep_m"]) - 0.5
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            dt, last = now - last, now
            t = d.telemetry()
            ceil, who_now, below = plan.out_alt, None, []
            for n, o in self.others(now).items():
                side = math.hypot(o[0] - x, o[1] - y)
                if o[2] > air and o[2] < t.z - 2.0:
                    below.append((o[2], side))             # T12-C14: never come down onto it
                # only a drone ABOVE us is ahead in the stack (a pair partner climbing beside us,
                # its pad >= parallel_pad_sep_m away, is not: T12 dry run, pads 25.5 m apart froze)
                if o[2] > air and side < min(need, pair_m) and o[2] > t.z + 2.0:
                    c = o[2] - math.sqrt(need * need - side * side)
                    if c < ceil:
                        ceil, who_now = c, n
            if who_now is not None and who_now != who:
                self.log.event(now, "stack_ceiling", node=self.name, other=who_now, ceiling_m=round(ceil, 1),
                               z=round(t.z, 1))
            who = who_now
            if zt >= plan.out_alt - 0.05 and abs(t.z - plan.out_alt) <= 0.5 and self.settled():
                break
            if self.guard((0.0, 0.0, max(w, 0.5) if zt < plan.out_alt else 0.0)):
                self.step(self.gov.brake())
                # (T12-25: never above the top: a held climb that overshot keeps the top as its target)
                zt, w = min(d.telemetry().z, plan.out_alt), 0.0
                self._sleep_tick(hz)
                continue
            ceil = stack_floor_ceiling(zt, ceil, below, need, pair_m)
            a = acc
            zmax, g = float(self.cfg["geofence"]["z_max"]), m.get("top_guard_m")
            if g is not None and ceil >= zmax - float(g):          # T11-13: gentle near the ceiling
                a = min(acc, float(m.get("top_climb_accel_mps2", 1.0)))
            if ceil - zt <= 0.05 and ceil < plan.out_alt - 0.05:
                waited += dt
            zt, w = stack_target_step(zt, w, ceil, rate, a, dt)
            self.step(self.gov.send(x, y, zt, velocity=(0.0, 0.0, w)))
            self._sleep_tick(hz)
        self.step(self.gov.finish())
        if waited > 0.5:
            self.log.event(self.clock(), "stack_wait", node=self.name, waited_s=round(waited, 1))

    def slot_xy(self):
        """Where we work while the line is at rest at y = 0 (before START)."""
        if self.role == "surveyor":
            return self.plan.lane_x[self.lane_rank(self.clock())], 0.0
        x, y, _z = self.relay_target(self.clock())[0]
        return x, y

    def fly_out(self):
        """Task 2.4: out along our transit track at 45 m, down to 20 m, to the slot."""
        plan = self.plan
        ga = self.mcfg.get("start_accel_mps2")
        self.set_state("outbound")
        pts = out_route(plan, self.name, self.pad, self.slot_xy())
        stack = bool(self.mcfg.get("launch_stack"))
        if not stack:
            self.fly_leg(pts[0][0], pts[0][1], plan.out_alt, start_accel=ga)
        if stack and self.role == "surveyor" and self.index:
            self._no_overtake_prev = plan.name_of("surveyor", self.index - 1)
        try:
            if stack:
                # T12-2: onto the track and along it as ONE smoothed route: stopping to settle after
                # the few metres sideways kept the column over our pad busy ~10 s (the stack waited)
                self.cruise_now = self.mcfg.get("transit_speed_mps")          # T12-12: 14 m/s
                route = [pts[0][:2], pts[1][:2]]
                if self.role == "surveyor" and getattr(plan, "launch_track_m", None):
                    # T12-22: leave the track diagonally lead m before our lane and end over our place
                    # (one route): stopping ON the track and sliding off made the next surveyor on that
                    # track brake ~100 m early and wait (dry run 46b9f5eb: lanes ~17 s apart)
                    sx, sy = self.slot_xy()
                    lead = abs(pts[1][1] - sy) + 10.0
                    if pts[1][0] - lead > pts[0][0] + 1.0:
                        route = [pts[0][:2], (pts[1][0] - lead, pts[1][1]), (sx, sy)]
                try:
                    self.fly_path(route, plan.out_alt, start_accel=ga)
                finally:
                    self.cruise_now = None
            else:
                self.fly_leg(pts[1][0], pts[1][1], plan.out_alt, start_accel=ga)
        finally:
            self._no_overtake_prev = None
        self.set_state("descending")
        z = plan.alt if self.role == "surveyor" else self.relay_target(self.clock())[0][2]   # T11: two heights
        if stack:                                  # T12-2: faster, with a planned slow-down at the end
            down = self.mcfg.get("launch_descent_mps", self.mcfg["descent_mps"])
            acc = self.mcfg.get("launch_vertical_accel_mps2", 2.0)
            if getattr(plan, "launch_track_m", None) and self.role != "surveyor":
                # T12-8 for relays: their places near the GCS are only ~20 m apart sideways and kept
                # apart by height, so a relay first takes its own height on its track, then slides in
                # (1 km dry run: relays 0 and 1 slid in both at the OUT layer, met at 23 m and held
                # for each other for good)
                self.vertical(z, down, accel=acc)
                sx, sy = self.slot_xy()
                self.fly_leg(sx, sy, z, start_accel=ga)
            elif getattr(plan, "launch_track_m", None):
                # T12-8: over our slot at the OUT layer first (the tracks run launch_track_m beside
                # it, so nobody ever flies over a slot), then straight down / up to the work height.
                # 1 km dry run: descending ON the track, the next drone on that track was held
                # over us for ~20 s.
                sx, sy = self.slot_xy()
                self.fly_leg(sx, sy, plan.out_alt, start_accel=ga)
                self.vertical(z, down, accel=acc)
            else:
                self.vertical(z, down, accel=acc)
        else:
            self.vertical(z, self.mcfg["descent_mps"])
        sx, sy = self.slot_xy()                   # (a relay's place may have moved a little)
        self.fly_leg(sx, sy, z, start_accel=ga)
        self.set_state("on_station")

    def no_overtake(self):
        """T12-7 (stacked launch): before flying east along our track, wait (hovering at the top of
        our climb) until the surveyor of the lane west of ours is level with us or further east, or
        is already coming down at its lane (or is lost / not heard). So we reach our lane after it
        reaches its own, and our radio hop to it stays one lane. 1 km dry run (T12): a pair
        partner held 18 s under the stack, the other reached its lane 166 m from the nearest
        stationed drone and was out of radio contact for 10 s."""
        prev = self.plan.name_of("surveyor", self.index - 1)
        if prev is None:
            return
        t = self.drone.telemetry()
        hold, t0, logged = (t.x, t.y, t.z), self.clock(), False
        while not self.stop_event.is_set():
            self.poll()
            e = self.table.get(prev)
            if (prev in self.lost or e is None or e.x >= hold[0] - 5.0
                    or e.state in ("descending", "on_station", "sweeping", "waiting_home")):
                break
            logged = True
            self.send_checked(*hold, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(self.drone.motion.rate_hz)
        if logged:
            self.log.event(self.clock(), "no_overtake_wait", node=self.name, prev=prev,
                           waited_s=round(self.clock() - t0, 2))

    # ----- home -------------------------------------------------------------------------------
    def y_stop(self):
        """The line's y where it stopped (shared schedule) - 0 if it never started."""
        sched = getattr(self, "route", None) or getattr(self, "near_route", None)
        if self.t0 is None or sched is None:
            return 0.0
        return sched.ref(min(max(0.0, self.clock() - self.t0), self.stop_tau(sched)))[1]

    def pad_busy(self):
        """D51: why we may not fly onto our pad now (None = free). From heartbeats only: a
        drone whose pad is closer than pad_sep_m to ours is taking off from it or coming
        down onto it; or one that is earlier in the landing order is waiting at its gate for
        a pad close to ours (it goes first)."""
        now = self.clock()
        my_rank = self.trickle_rank(self.name)
        for n in self.table.names():
            if n in (self.name, GCS) or n in self.lost:
                continue
            e = self.table.get(n)
            pad = e.extra.get("pad")
            if pad is None or can_pair(tuple(pad), self.home_pad, self.plan.pad_sep_m):
                continue
            if now - e.recv_t > 3.0 and e.state != "landing":
                continue                          # not heard for 3 s (and not coming down)
            if e.state in PAD_BUSY_STATES:
                return f"pad:{n}"
            if e.state == "at_gate" and self.trickle_rank(n) < my_rank:
                return f"first:{n}"
        return None

    def wait_at_gate(self):
        """D51: at our gate point (off the shared route), wait until our pad has been free for
        gate_free_s (hysteresis against two drones deciding in the same heartbeat period).
        T7r2 dry runs: a drone waiting ON the route's end was run into by the next drone home
        (19.96 m). So a drone that has to wait first climbs to gate_wait_alt_m (70 m): 25 m
        above the 45 m homecoming traffic and 50 m above the relays. Returns the height it
        waited at."""
        free_since, t_wait, logged = None, self.clock(), False
        need = self.mcfg.get("gate_free_s", 1.0)
        t = self.drone.telemetry()
        hold = [t.x, t.y, t.z]
        while not self.stop_event.is_set():
            self.poll()
            why = self.pad_busy()
            now = self.clock()
            if why is None:
                free_since = free_since if free_since is not None else now
                if now - free_since >= need:
                    break
            else:
                free_since = None
                if not logged:
                    self.set_state("at_gate", reason=why)
                    self.gate_waits += 1
                    logged = True
                    self.vertical(self.mcfg["gate_wait_alt_m"], self.mcfg["climb_mps"])
                    hold[2] = self.drone.telemetry().z
            self.send_checked(*hold, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(self.drone.motion.rate_hz)
        if logged:
            self.log.event(self.clock(), "gate_wait", node=self.name, waited_s=round(self.clock() - t_wait, 2),
                           z=round(hold[2], 1))
        return hold[2]

    def give_way_height(self, wait_z):
        """D34 (b) gives way back down at the height we waited at - but only if the column
        below us is free: otherwise where we are. T7r2 dry run (clean seed 40): relay 2, on
        its way home over relay 0 (still waiting at 20 m, 5.5 m to the side), gave way and
        tried to descend onto it; the hold stopped the descent forever, relay 1 queued behind
        relay 2 and relay 0 waited for relay 1: deadlock until the time limit."""
        t = self.drone.telemetry()
        if t.z <= wait_z + 0.5:
            return wait_z
        heights = [wait_z + (t.z - wait_z) * f for f in (0.0, 0.25, 0.5, 0.75)]
        if any(self.conflict((t.x, t.y, h), quiet=True) for h in heights):
            self.log.event(self.clock(), "give_way_stay", node=self.name, z=round(t.z, 1), wanted_z=round(wait_z, 1))
            return t.z
        return wait_z

    def trickle_home(self):
        """T7r2 trickle recall (D32-D35 rules kept): wait for GO HOME, climb to recall_alt_m,
        fly home_route() to the pad gate, wait there until our pad is free (D51), fly on to
        above our home pad, descend, LAND."""
        d, plan, m = self.drone, self.plan, self.mcfg
        alt = m["recall_alt_m"]
        up = m.get("recall_climb_mps", m["climb_mps"])
        offset = bool(m.get("recall_offset"))
        if offset and self.role == "surveyor" and "home" not in self.grants:
            # T12-3: climb where we are, now, to R_SAFE + launch_stack_margin_m under the recall
            # height (the surveyors are a lane apart; still "waiting_home"). Not higher: the line's
            # radio hops to the relays (at the work heights) stay short (s1-s0 at 78/30 m: 96 m).
            wz = alt - (self.params["R_SAFE"] + m.get("launch_stack_margin_m", 4.0))
            if wz > d.telemetry().z + 0.5:
                self.vertical(wz, up)
        if offset and self.role == "surveyor" and m.get("close_lanes_waiting", True):
            self.wait_home_closing_lanes()
        elif self.role == "relay" and hasattr(self, "relay_target") and self.t0 is not None \
                and m.get("relay_hold_chain_waiting", True):
            self.hold_chain_waiting()
        else:
            self.wait_for(lambda: "home" in self.grants, "GO HOME")
        wait_z = d.telemetry().z
        y_stop = self.y_stop()
        merged = False
        while True:
            try:
                if offset and self.role != "surveyor" and not merged and m.get("land_stack"):
                    # T12-21: a relay waiting next to the pad field goes down to gate_wait_alt_m (the
                    # lower layer) first: the straight legs to the pads at the recall height pass over
                    # it (dry run 0664fe23: relay 0 waited at 50 m, 24 m under the legs, inside their
                    # 27 m clearance; the next lander waited for it and it for the lander)
                    t = d.telemetry()
                    near = min(math.hypot(t.x - p[0], t.y - p[1]) for p in plan.home_pads.values())
                    low = float(m.get("gate_wait_alt_m", t.z))
                    if near < 60.0 and low < t.z - 1.0:
                        self.vertical(low, m.get("launch_descent_mps", 5.0),
                                      accel=m.get("launch_vertical_accel_mps2", 2.0))
                    if near < 60.0:
                        # T12-32: ... and also waits there for its turn in the landing order (the drone
                        # before it has begun its pad approach), then climbs: waiting at the recall
                        # height on its own spot, it stood on that drone's straight pad leg and each
                        # waited for the other (fa0ec840 seed 2)
                        self.merge_wait()
                        merged = True
                        self.wait_order()
                if offset and self.role != "surveyor" and not merged:
                    # T12-3: a relay waits for its turn at its work height, under the home traffic,
                    # and climbs only once the drone before it has passed (1 km dry run: relays
                    # climbed first, 22-30 m beside the track; the queued traffic held for them
                    # while they waited for it: deadlock)
                    self.merge_wait()
                    merged = True
                self.set_state("climbing")
                self.vertical(alt, up)
                self.top_pause(alt)
                if offset and self.role == "surveyor":
                    self.merge_wait()
                self.set_state("to_pad")
                t = d.telemetry()
                pts = home_route(plan, self.name, (t.x, t.y), y_stop, self.home_pad)
                pre, post = pts[:-2], pts[-2:]
                if pre:
                    self.cruise_now = m.get("transit_speed_mps")                 # T12-12: 14 m/s
                    try:
                        if m.get("land_stack"):
                            # T12-4: the route's end lies near the gate points; a drone that left it for
                            # its gate is no longer "ahead" on our path. Stop R_SAFE + 10 m short of the
                            # end until the end is clear (1 km dry run: 19.98 m to a drone flying to its
                            # gate 22 m from the route's end)
                            # T12-21: only to the hold point; from there straight to above our pad
                            first, rest = _split_before_end(
                                [(t.x, t.y)] + [tuple(p) for p in pre], self.params["R_SAFE"] + 10.0)
                            if first:
                                self._leg_keepout = bool(m.get("leg_keepout", True))     # T12-35
                                try:
                                    self.fly_path(first, alt, speed=m.get("recall_speed_mps"),
                                                  start_accel=m.get("start_accel_mps2"))
                                finally:
                                    self._leg_keepout = False
                        else:
                            self.fly_path(pre, alt, speed=m.get("recall_speed_mps"),
                                          start_accel=m.get("start_accel_mps2"))
                    finally:
                        self.cruise_now = None
                break
            except GiveWay as g:
                self.give_way(g.other, g.held_s, self.give_way_height(wait_z))
        # To our own gate point (off the shared route), then wait there if our pad is busy.
        # The gate and pad legs at queue speed (T6g D31 a: 5 m/s, 1.5 m/s^2): the back pad
        # row is only 6 m from the fence's west edge, so an overshoot must stay small.
        stack = bool(m.get("land_stack"))
        if stack:
            # T12-21: from the hold point (R_SAFE + 10 m before the shared route's end) straight to
            # above our own pad, once the drone before us in the landing order has begun its own pad
            # approach and nothing airborne is within R_SAFE + margin of that straight leg. No shared
            # route end, no gate: consecutive landers (pads on opposite sides of the field) approach
            # at the same time. Dry run 52333ae3: through the shared end and gate, one landing every
            # ~34 s, strictly one after the other.
            z = alt
            self.wait_direct_clear(z)
            self.set_state("pad_approach")
            self.fly_path([tuple(self.home_pad)], z, tol=self.fcfg["land_align_tolerance_m"] + 0.7,
                          speed=m.get("stack_pad_speed_mps", m["queue_speed_mps"]),
                          accel=m.get("stack_pad_accel_mps2", m["queue_accel_mps2"]))
        else:
            self.fly_path(post[:1], alt, speed=m["queue_speed_mps"], accel=m["queue_accel_mps2"])
            z = self.wait_at_gate()
            self.set_state("pad_approach")
            self.fly_path(post[1:], z, tol=self.fcfg["land_align_tolerance_m"] + 0.7, speed=m["queue_speed_mps"],
                          accel=m["queue_accel_mps2"])
        self.set_state("landing")
        if stack:
            self.stacked_descent()
        else:
            self.vertical(plan.land_from_m, m["recall_descent_mps"], accel=m["recall_descent_accel_mps2"])
        self.step(d.set_mode("LAND"))
        self.step(d.wait_disarmed())
        self.pad = self.home_pad
        t = d.telemetry()
        self.log.event(self.clock(), "landed", node=self.name, gps_node=self.name, sortie=self.k,
                       pad=list(self.home_pad), off_pad_m=round(math.hypot(t.x - self.pad[0], t.y - self.pad[1]), 2))
        self.set_state("landed")

    # ----- T12-4: stacked landings (the stacked launch in reverse) -----------------------------
    def _airborne_others(self):
        """Other drones that count as airborne for the stacked landing: heard, not lost, and not
        on a pad (a drone still LANDING counts until its heartbeat says landed: D48 a, R_SAFE
        holds down to the pad). {name: (x, y, z)} dead-reckoned, from our own table."""
        out = {}
        pos = self.others(self.clock())
        for n, o in pos.items():
            e = self.table.get(n)
            st = e.state if e is not None else None
            if st in (None, "ground", "ready", "landed", "swapping", "lost", "killed", "failed"):
                continue
            if n in getattr(self, "down", ()):
                # T12-30: the GCS (which hears the pads) says it is on its pad. Out of radio range
                # of the pads (at 74 m, ~110 m away) our own table can keep a landed drone as
                # "landing" at 20-30 m for good (failure set, relay killed: a pad leg blocked 3,100 s)
                continue
            if o[2] <= self.fcfg["airborne_above_m"] and st != "landing":
                continue
            if st == "landing" and o[2] <= 5.0 and self.clock() - e.recv_t > 5.0:
                # T12-27: last heard landing, low, and silent since: on its pad (a drone on the ground is
                # out of radio range of one at 74 m ~110 m away; dry run 042cd7be seed 1: a landed drone
                # stayed "landing" in our table and blocked our pad leg for good)
                continue
            out[n] = o
        return out

    def wait_above_pad_clear(self, z, gate=None):
        """We wait where we are: at the end of the shared route at the recall height; the drones
        behind queue on the track (follow rule). (Dropping to gate_wait_alt_m there, as D51's
        wait_at_gate does, deadlocked 6 of 8 dry-run seeds: one waiter's drop blocked the next.)
        T12-4: at our gate point, wait until the point over our home pad at height z is at least
        R_SAFE + launch_stack_margin_m (3D) from every airborne drone, and no drone earlier in the
        landing order is waiting for (or flying to) a point over a pad within that distance of
        ours. Replaces D51's 'no pad within 24 m in use' (wait_at_gate) when mission.land_stack is
        on: the descent itself keeps the distance (stacked_descent). Returns z."""
        m = self.mcfg
        need = self.params["R_SAFE"] + m.get("launch_stack_margin_m", 4.0)
        px, py = self.home_pad
        my_rank = self.trickle_rank(self.name)
        t = self.drone.telemetry()
        hold, t0, logged, why = (t.x, t.y, t.z), self.clock(), False, None
        while not self.stop_event.is_set():
            self.poll()
            why = None
            for n, o in self._airborne_others().items():
                if math.dist(o, (px, py, z)) < need:
                    why = f"over_pad:{n}"
                    break
                if gate is not None and math.dist(o, (gate[0], gate[1], z)) < need:
                    why = f"gate:{n}"
                    break
            if why is None:
                for n in self.table.names():
                    e = self.table.get(n)
                    if n in (self.name, GCS) or n in self.lost or e is None:
                        continue
                    pad = e.extra.get("pad")
                    if (pad and e.state in ("at_gate", "pad_approach") and self.trickle_rank(n) < my_rank
                            and math.hypot(pad[0] - px, pad[1] - py) < need):
                        why = f"first:{n}"
                        break
            if why is None:
                break
            if not logged:
                self.set_state("at_gate", reason=why)
                self.gate_waits += 1
                logged = True
            self.send_checked(*hold, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(self.drone.motion.rate_hz)
        if logged:
            self.log.event(self.clock(), "gate_wait", node=self.name, waited_s=round(self.clock() - t0, 2),
                           z=round(hold[2], 1), stacked=True)
        return z

    def stacked_descent(self):
        """T12-4: down over our pad to land_from_m under a moving FLOOR: every airborne drone
        less than need = R_SAFE + launch_stack_margin_m away sideways and below us keeps us need
        away in 3D (floor = its height + sqrt(need^2 - sideways^2)); a drone still landing counts
        until it has landed (heartbeat). recall_descent_mps with a planned slow-down
        (recall_descent_accel_mps2); the safety hold runs on top. So the next drone in a pad block
        comes down right behind the one landing, instead of waiting at its gate for the whole
        landing (D51, about 40 s per landing in the 1 km world)."""
        plan, m, d = self.plan, self.mcfg, self.drone
        rate = m.get("stack_descent_mps", m["recall_descent_mps"])                  # T12-18
        acc = m.get("stack_descent_accel_mps2", m["recall_descent_accel_mps2"])
        need = self.params["R_SAFE"] + m.get("launch_stack_margin_m", 4.0)
        hz = d.motion.rate_hz
        t = d.telemetry()
        # T12-28: straight down over the pad's CENTRE (not where the pad approach ended, up to ~1.2 m
        # off): on the shipped pads, 6 m apart, drones parked 0.7-0.9 m off their pads left a neighbour
        # 5.1-5.3 m away, under the 5.5 m parked limit (042cd7be seeds 5 and 6)
        x, y = self.home_pad
        zt = t.z
        w, last, waited, who = 0.0, self.clock(), 0.0, None
        bottom = plan.land_from_m
        pair_m = float(m["parallel_pad_sep_m"]) - 0.5      # (as _stacked_loop: partners do not count)
        self.gov.set_vertical_limits(rate, acc)
        try:
            while not self.stop_event.is_set():
                self.poll()
                now = self.clock()
                dt, last = now - last, now
                t = d.telemetry()
                floor, who_now = bottom, None
                for n, o in self._airborne_others().items():
                    side = math.hypot(o[0] - x, o[1] - y)
                    if side < min(need, pair_m) and o[2] < t.z - 2.0:   # only a drone BELOW us
                        f = o[2] + math.sqrt(need * need - side * side)
                        if f > floor:
                            floor, who_now = f, n
                if who_now is not None and who_now != who:
                    self.log.event(now, "stack_floor", node=self.name, other=who_now, floor_m=round(floor, 1),
                                   z=round(t.z, 1))
                who = who_now
                # (at or BELOW the bottom: dry run 7b0762d5, the descent overshot to 0.4 m, a hold for a
                # parked drone reset our target there, and "within 0.5 m of 3 m" never came: stuck)
                if zt <= bottom + 0.05 and t.z <= bottom + 0.5 and self.settled():
                    break
                if self.guard((0.0, 0.0, -max(w, 0.5) if zt > bottom else 0.0)):
                    self.step(self.gov.brake())
                    zt, w = d.telemetry().z, 0.0
                    self._sleep_tick(hz)
                    continue
                room = zt - floor
                if room <= 0.05:
                    w = 0.0                        # at (or under) the floor: hold this height
                    zt = min(zt, floor) if room >= 0 else max(zt, min(t.z, floor))
                    waited += dt if floor > bottom + 0.05 else 0.0
                else:
                    w = min(rate, w + acc * dt, math.sqrt(2.0 * 0.8 * acc * room))
                    zt = max(floor, zt - w * dt)
                self.step(self.gov.send(x, y, zt, velocity=(0.0, 0.0, -w)))
                self._sleep_tick(hz)
            self.step(self.gov.finish())
        finally:
            self.gov.reset_limits()
        if waited > 0.5:
            self.log.event(self.clock(), "stack_floor_wait", node=self.name, waited_s=round(waited, 1))

    def wait_order(self):
        """T12-32: hold where we are until the drone before us in the landing order has begun its pad
        approach (or landed, or is lost / on its pad by the GCS's DOWN list)."""
        order = self.landing_order()
        prev = order[order.index(self.name) - 1] if self.name in order and order.index(self.name) > 0 else None
        if prev is None:
            return
        t = self.drone.telemetry()
        hold = (t.x, t.y, t.z)
        while not self.stop_event.is_set():
            self.poll()
            e = self.table.get(prev)
            if (prev in self.lost or prev in getattr(self, "down", ()) or e is None
                    or e.state not in ("waiting_home", "climbing", "merge_wait", "to_pad", "giving_way", "at_gate")):
                return
            self.send_checked(*hold, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(self.drone.motion.rate_hz)

    @staticmethod
    def leg_dist(a, b, z, o):
        """3D distance from o (x, y, z) to the straight leg a -> b (xy) flown at height z."""
        L2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2
        f = 0.0 if L2 == 0 else max(0.0, min(1.0, ((o[0] - a[0]) * (b[0] - a[0]) + (o[1] - a[1]) * (b[1] - a[1])) / L2))
        return math.dist(o, (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), z))

    @classmethod
    def leg_blocked_by(cls, a, b, z, o, need, behind_ok=False, r_safe=0.0):
        """Does a drone at o block our straight leg a -> b at height z? T12-38: not when behind_ok
        (it comes after us in the landing order) and it is BEHIND the leg's start (its nearest point
        on the leg is the start) at least r_safe away in 3D: along the leg our distance to it only
        grows. R_COMM 75 seed 1 (1584da75): surveyor 3 followed relay 12 in and stopped 26.8 m
        behind its hold point (clearance 27 m) before 12 got there; 12 waited 1,700 s."""
        if behind_ok:
            dx, dy = b[0] - a[0], b[1] - a[1]
            if (o[0] - a[0]) * dx + (o[1] - a[1]) * dy <= 0.0 and math.dist(o, (a[0], a[1], z)) >= r_safe:
                return False
        return cls.leg_dist(a, b, z, o) < need

    @classmethod
    def leg_keepout_cap(cls, me, ahead, leg_a, leg_b, z, need, accel):
        """T12-35: speed cap so that we stop before entering the corridor (need + 3 m) around the pad
        leg of the drone before us in the landing order while it waits at its hold point for that leg
        to be clear. `ahead` is our position a few metres further along our own path: only moving
        INTO the corridor is capped (moving out, or along it outward, is free; inside it already we
        may leave). Failure set c01 on cc94b49f: relay 12, following relay 16, crept to 15.5 m from
        16's leg; 16 waited for it, it followed 16: neither moved for 3,100 s."""
        d_now = cls.leg_dist(leg_a, leg_b, z, me)
        if cls.leg_dist(leg_a, leg_b, z, ahead) >= d_now - 1e-6:
            return math.inf
        room = d_now - (need + 3.0)
        return math.sqrt(2.0 * accel * room) if room > 0 else 0.0

    def wait_direct_clear(self, z):
        """T12-21: hold where we are (the hold point) until (a) the drone before us in the landing order
        has begun its pad approach (or landed, or is lost), and (b) no airborne drone is within
        R_SAFE + launch_stack_margin_m (3D) of the straight leg from here to above our pad at z.
        From our own neighbour table (heartbeats). State "at_gate" while we wait."""
        m = self.mcfg
        need = self.params["R_SAFE"] + m.get("launch_stack_margin_m", 4.0)
        order = self.landing_order()
        prev = order[order.index(self.name) - 1] if self.name in order and order.index(self.name) > 0 else None
        px, py = self.home_pad
        t = self.drone.telemetry()
        hold, t0, logged = (t.x, t.y, t.z), self.clock(), False
        a, b = (hold[0], hold[1]), (px, py)
        L2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2

        def seg_dist(o):
            f = 0.0 if L2 == 0 else max(0.0, min(1.0, ((o[0] - a[0]) * (b[0] - a[0]) + (o[1] - a[1]) * (b[1] - a[1])) / L2))
            q = (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), z)
            return math.dist(o, q)
        why = None
        while not self.stop_event.is_set():
            self.poll()
            why = None
            e = self.table.get(prev) if prev else None
            if (prev and prev not in self.lost and prev not in getattr(self, "down", ()) and e is not None
                    and e.state in ("waiting_home", "climbing", "merge_wait", "to_pad", "giving_way", "at_gate")):
                why = f"order:{prev}"
            else:
                mine = self.trickle_rank(self.name)
                for n, o in self._airborne_others().items():
                    if self.leg_blocked_by(a, b, z, o, need, behind_ok=self.trickle_rank(n) > mine,
                                           r_safe=self.params["R_SAFE"] + 1.0):
                        why = f"leg:{n}"
                        break
            if why is None:
                break
            if not logged:
                self.set_state("at_gate", reason=why)
                logged = True
            self.send_checked(*hold, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(self.drone.motion.rate_hz)
        if logged:
            self.log.event(self.clock(), "gate_wait", node=self.name, waited_s=round(self.clock() - t0, 2),
                           z=round(hold[2], 1), stacked=True, last_reason=why)

    def wait_point_clear(self, xy, z):
        """T12-4: hold where we are until no airborne drone is within R_SAFE + launch_stack_margin_m
        (3D) of the point (xy, z)."""
        need = self.params["R_SAFE"] + self.mcfg.get("launch_stack_margin_m", 4.0)
        order = self.landing_order()
        prev = order[order.index(self.name) - 1] if self.name in order and order.index(self.name) > 0 else None
        t = self.drone.telemetry()
        hold, t0, logged = (t.x, t.y, t.z), self.clock(), False
        while not self.stop_event.is_set():
            self.poll()
            near = [n for n, o in self._airborne_others().items() if math.dist(o, (xy[0], xy[1], z)) < need]
            # ... and the route's end is taken in landing order: the drone before us has gone on to its
            # gate / pad or landed (1 km dry run: relays 0 and 1 waited 30 m apart for the end and both
            # set off when it cleared; 19.8 m)
            e = self.table.get(prev) if prev else None
            if (prev and prev not in self.lost and prev not in getattr(self, "down", ()) and e is not None
                    and e.state in ("waiting_home", "climbing", "merge_wait", "to_pad", "giving_way")):
                near.append(prev)
            if not near:
                break
            logged = True
            self.send_checked(*hold, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(self.drone.motion.rate_hz)
        if logged:
            self.log.event(self.clock(), "route_end_wait", node=self.name, waited_s=round(self.clock() - t0, 2))

    def top_pause(self, z):
        """T12-12 (T12 Review 3, Dev 3's measurement): after a climb that ends within top_guard_m of
        the ceiling, hold top_pause_s at the top before anything else (a climb then a turn overshot
        by 3.4-4.2 m on the real autopilot)."""
        m = self.mcfg
        g, p = m.get("top_guard_m"), m.get("top_pause_s")
        if not g or not p or z < float(self.cfg["geofence"]["z_max"]) - float(g):
            return
        t = self.drone.telemetry()
        end = self.clock() + float(p)
        while self.clock() < end and not self.stop_event.is_set():
            self.poll()
            self.send_checked(t.x, t.y, z, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(self.drone.motion.rate_hz)

    def wait_home_closing_lanes(self):
        """T12-31: wait for GO HOME where the line stopped, but if a surveyor west of us is gone (the
        GCS confirmed it LOST, or we have not heard it for lane_cutoff_s: lane_rank, decision 88) fly
        west at our waiting height into our new lane. Every surveyor east of the hole does the same at
        once, so their spacing stays a lane and the line bridges the hole again: the cut-off part is
        heard, the GCS confirms the dead one, and the recall goes on. Failure set (c03, c12): a
        surveyor killed during the line's last pass left the east part of the waiting line out of
        contact for good and the recall never ended."""
        d = self.drone
        while not self.stop_event.is_set():
            self.poll()
            if "home" in self.grants:
                return
            t = d.telemetry()
            now = self.clock()
            # (west neighbours gone = confirmed LOST, or silent close_silent_s (30 s): under 10 % loss or
            # BER 1e-4 the lane rule's 10 s moved waiting surveyors west for live neighbours; and back
            # east when it is heard again. Failure set on 9fcf99bd: c08, c09 stalled with the line cut)
            line = [self.plan.name_of("surveyor", i) for i in sorted(self.plan.lane_x)]
            sus = self.suspected(line, now, ("sweeping", "stopping", "waiting_home", "on_station", "climbing",
                                             "merge_wait", "to_pad"),
                                 silent_s=self.mcfg.get("close_silent_s", 30.0))
            rank = sum(1 for n in line[:line.index(self.name)] if n not in self.lost and n not in sus)
            x_new = self.plan.lane_x.get(rank)
            if x_new is not None and abs(x_new - t.x) > 5.0:
                self.log.event(self.clock(), "lane_close_waiting", node=self.name, from_x=round(t.x, 1),
                               to_x=round(x_new, 1), rank=rank)
                self.fly_leg(x_new, t.y, t.z, start_accel=self.mcfg.get("start_accel_mps2"))
                continue
            self.hover_tick()
            time.sleep(0.05)
        raise RuntimeError("stopped while waiting for GO HOME")

    def merge_wait(self):
        """T12-3: at the recall height, where we stopped on the line, wait until the drone just
        before us in the landing order is level with us on the track beside the line (at most
        recall_merge_ahead_m further east), has landed, is lost or is not heard of; then merge.
        From our own neighbour table (heartbeats) only."""
        m = self.mcfg
        order = self.landing_order()
        if self.name not in order or order.index(self.name) == 0:
            return
        prev = order[order.index(self.name) - 1]
        ahead = m.get("recall_merge_ahead_m", 10.0)
        t = self.drone.telemetry()
        hold, t0, logged = (t.x, t.y, t.z), self.clock(), False
        # "level": a surveyor compares x along the line; a relay compares the arc length along the
        # relay path (the drone before it passes beside it on the path's offset track)
        path = self.plan.relay_geo.path((self.plan.x_near, self.y_stop())) if self.role != "surveyor" else None

        back = m.get("recall_merge_back_m", 0.0)

        def level(e):
            # level with us AND either on its way (>= 4 m/s) or already 10 m past our merge point:
            # 1 km dry run, a relay merged beside the one before it while that one crawled in a
            # queue backed up from the gate (19.9 m)
            moving = math.hypot(e.vx, e.vy) >= 4.0
            if path is None:
                return e.x <= hold[0] + ahead and (moving or e.x <= hold[0] - back - 10.0)
            sp, sm = _project(path, (e.x, e.y)), _project(path, hold[:2])
            return sp <= sm + ahead and (moving or sp <= sm - back - 10.0)
        while not self.stop_event.is_set():
            self.poll()
            e = self.table.get(prev)
            if (prev in self.lost or prev in getattr(self, "down", ()) or e is None
                    or e.state in ("landed", "swapping", "ready", "pad_approach", "landing") or level(e)):
                break
            if not logged:
                self.set_state("merge_wait", prev=prev)
                logged = True
            self.send_checked(*hold, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(self.drone.motion.rate_hz)
        if logged:
            self.log.event(self.clock(), "merge_wait", node=self.name, prev=prev, waited_s=round(self.clock() - t0, 2))

    def swap_battery(self):
        """D49 / D48 d: the battery is swapped on the pad (swap_s, sim s), new pack id."""
        self._battery_tick()
        self.set_state("swapping")
        t0 = self.clock()
        old = self.packs[-1]
        used = round(100.0 - self.battery_pct(), 1)
        self.sleep_sim(self.mcfg["swap_s"])
        self.packs.append(self.pack_id(len(self.packs) + 1))
        self.flown_s, self._air_since = 0.0, None
        self.log.event(self.clock(), "battery_swap", node=self.name, sortie=self.k, old_pack=old,
                       new_pack=self.packs[-1], used_pct=used, start_t=round(t0, 2), swap_s=self.mcfg["swap_s"])


def stack_rest_height(z, ceil, settled, overshoot_m):
    """T12-C14 (live decision, the GCS's release): the height a drone climbing in the stack must be
    counted at: where it will come to REST, not where it is now. A drone above its ceiling comes down
    to it (T12-25); one that has not stood still yet may be overshooting its hold by up to overshoot_m
    (real autopilot: 3-4 m) and come down by that much. Camera run b66b8b89: the next drone was released
    at the top (32.2 m) of an overshoot whose rest was 26.1 m; the two met at 19.97 m."""
    return min(ceil, z if settled else z - overshoot_m)


def stack_floor_ceiling(zt, ceil, below, need, pair_m):
    """T12-C14 (drone rule): the ceiling a drone in the stack may come DOWN to. `below`: [(height,
    sideways distance)] of the airborne drones under it whose column is closer than min(need, pair_m).
    It never comes down to within `need` (3D) of one of them; already closer, it stays where it is
    (the one below has its own ceiling under us and waits). Going up is never limited by this."""
    floor = max((z + math.sqrt(need * need - s * s) for z, s in below if s < min(need, pair_m)), default=-math.inf)
    return max(ceil, min(zt, floor))


def stack_target_step(zt, w, ceil, rate, accel, dt):
    """T12-25: one step of the stacked climb's target height zt (and its speed w) toward the ceiling
    `ceil` (the top, or R_SAFE + margin under the drone above): up at most `rate` with a planned
    slow-down at `accel`; at the ceiling it stays; ABOVE it (the drone overshot, or the drone above
    came lower) it comes down at `rate`. Real simulator (Dev 3, run two1_s1 on d567fedb): a drone that
    overshot its 26 m top by 3 m had its target reset to its own height by a hold, and the old step
    (zt = min(zt, max(drone z, ceil))) only followed the drone down: 1 mm/s, the launch stalled 510 s."""
    room = ceil - zt
    if room < -0.05:
        return max(ceil, zt - rate * dt), 0.0
    if room <= 0.05:
        return ceil, 0.0
    w = min(rate, w + accel * dt, math.sqrt(2.0 * 0.8 * accel * room))
    return min(ceil, zt + w * dt), w


def _split_before_end(pts, d):
    """T12-4: [p0 (where we are), p1, ...] -> (corners up to the point d before the end, including
    it; the corners after it to the end). If the whole route is shorter than d: ([], route)."""
    total = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    cut = total - d
    if cut <= 1.0:
        return [], list(pts[1:])
    acc = 0.0
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        L = math.dist(a, b)
        if acc + L >= cut:
            f = (cut - acc) / L if L > 0 else 0.0
            h = (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
            return list(pts[1:i + 1]) + [h], list(pts[i + 1:])
        acc += L
    return list(pts[1:]), [pts[-1]]


class SortieSurveyor(SortieMixin, MissionSurveyor):
    """A surveyor of the T7r2 mission (sweep as T6; per-sortie schedule; camera reports)."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.t7_init()

    def reset_sortie(self):
        self.route = LineSchedule(self.x, self.plan.y_turn, *self.plan.route_args)
        self.resync = PassResync(self.mcfg["catchup_mps"])
        self._last_sweep_t = None
        self.lane_now = None                     # the first lane of a sortie applies at once (decision 79)

    def stop_point(self, x, y):
        """T7r2: a surveyor still behind the shared schedule when the line stops (held up
        earlier) stops short by its remaining lag instead of chasing the turn-row point at
        full speed (dry run: it overshot the turn row by 14.5 m and stretched the chain's last
        hop to 97 m). The relays follow its heard position, so the chain still ends at it."""
        lag = getattr(self.resync, "lag", 0.0)
        if lag > 0.5:
            ux, uy = self.resync.dir
            return x - lag * ux, y - lag * uy
        return x, y

    def lane_rank(self, now):
        """T7r2: the lane we fly = the number of working surveyors west of us. If a surveyor
        fails (confirmed LOST by the GCS, review 1 problem 12), the ones east of it close up by
        one lane, so every hop of the line stays one lane spacing (connectivity, limit 1.4);
        the east-most lane is then not covered (full surveyor recovery is T6f). Every planned
        surveyor counts unless the GCS confirmed it LOST and we no longer hear it."""
        if self.t0 is None:                   # forming: our planned lane, closed up past the
            return self.index - sum(1 for i in range(self.index)      # surveyors already lost
                                    if self.plan.name_of("surveyor", i) in self.lost)
        line = [self.plan.name_of("surveyor", i) for i in sorted(self.plan.lane_x)]
        # T7r2 review 1, problem 12: close up for a western surveyor the GCS has confirmed LOST
        # (and that we no longer hear: gone()). Short silences (3 s) no longer move anyone
        # sideways: under loss the drones' views of "who is silent" differ.
        # Decision 88 (D52, departs from the review's default): a surveyor CUT OFF from the
        # GCS can never receive that confirmation. Node dry runs, surveyor 4 killed mid-line
        # (seeds 120, 133, 233): surveyors 5-8 were 110 m from surveyor 3 (out of range), the
        # GCS heard none of 4-8 and could not tell which had failed, so it never confirmed;
        # nobody closed up and the recall waited for ever. So a western neighbour silent for
        # lane_cutoff_s (10 s, the end of a silent run as relays use it) also counts as gone.
        # Normally the GCS's LOST (about 3-5 s) comes first; 10 s of silence is far rarer
        # under packet loss than 3 s, and the lane floor (decisions 80, 83) still applies.
        relays = [self.relay_names[k] for k in sorted(self.relay_names)]
        sus = self.suspected(relays[-1:] + line, now, ("sweeping", "stopping", "waiting_home", "on_station"),
                             silent_s=self.mcfg["lane_cutoff_s"])
        rank = sum(1 for n in line[:line.index(self.name)] if not self.gone(n, now) and n not in sus)
        return max(rank, self.lane_floor(now, line))

    def lane_floor(self, now, line=None, sus=None):
        """The lowest lane we may take: one east of every western neighbour we hear flying a
        lane now (decision 80). That neighbour's lane is the one it ANNOUNCES in its heartbeat
        (decision 83: extra "lane", so a neighbour closing up frees its lane at once and the
        line closes up together, not one drone every 8 s), else the one nearest its position."""
        if line is None:
            line = [self.plan.name_of("surveyor", i) for i in sorted(self.plan.lane_x)]
        sus = sus or set()                    # (a neighbour silent > lane_suspect_s is skipped below)
        floor = 0
        # Decision 80: never at or west of a western neighbour we HEAR flying its lane now
        # (its lane from its heard position). T7r2 dry run, 30 % loss: surveyor 7 suspected
        # someone further west and closed up into lane 6 while surveyor 6, which heard
        # everyone, kept flying lane 6 (19.95 m). Views of "who is silent" differ under loss;
        # an occupied lane we can see is never ours.
        lanes = sorted(self.plan.lane_x.items())
        for n in line[:line.index(self.name)]:
            e = self.table.get(n)
            if e is None or n in sus or self.gone(n, now) or e.state not in ("sweeping", "stopping"):
                continue
            if self.silent_for(e, now) > self.mcfg["lane_suspect_s"]:
                continue
            their = e.extra.get("lane") if e.extra and e.extra.get("lane") is not None \
                else min(lanes, key=lambda kv: abs(kv[1] - e.x))[0]
            floor = max(floor, their + 1)
        return min(floor, max(self.plan.lane_x))

    def settled_lane(self, now):
        """lane_rank(), but a NEW lane only once it has held for lane_settle_s (decision 79).
        T7r2 dry runs, 20-30 % loss: ranks flipped 30-160 times in one sweep (neighbours
        going silent for 3 s and back), each flip a 55 m move sideways, some toward a
        neighbour still flying its lane."""
        r = self.lane_rank(now)
        cur = getattr(self, "lane_now", None)
        if cur is None or r == cur:
            self._lane_cand = None
            return r if cur is None else cur
        floor = self.lane_floor(now)
        if r > cur and r == floor:
            # pushed EAST by a neighbour we hear in (or announcing) our lane: at once
            self._lane_cand = None
            return r
        settle = self.mcfg.get("lane_settle_s", 0.0)
        cand = getattr(self, "_lane_cand", None)
        if cand is None or cand[0] != r:
            self._lane_cand = cand = (r, now)
        return r if now - cand[1] >= settle else cur

    def send_checked(self, x, y, z, velocity=None, acceleration=None):
        """While sweeping, the schedule's x (our planned lane) is replaced by the lane our rank
        gives (lane_rank); everything else as MissionDrone.send_checked."""
        if self.state in ("sweeping", "stopping") and abs(x - self.x) < 1e-6:
            # Decision 78: after the RECALL the lane never changes (the line is stopping; a
            # lane shift then only moves us sideways toward a neighbour). T7r2 dry run, 30 %
            # loss: the east surveyor's rank flapped 8-7-6-5-4 while stopping and it flew 30 m
            # sideways toward surveyor 7 waiting in lane 7 (19.96 m).
            r = self.lane_now if (self.stop_after is not None and self.lane_now is not None) \
                else self.settled_lane(self.clock())
            if r != self.lane_now:
                self.log.event(self.clock(), "lane_shift", node=self.name, frm=self.lane_now, to=r)
                self.lane_now = r
            x = self.plan.lane_x[r]
            self.extra["lane"] = r
        return MissionDrone.send_checked(self, x, y, z, velocity=velocity, acceleration=acceleration)

    def on_confirmed(self, s, img, u, v):
        """T7r2 (D48 f): the report also carries the reporting drone's pose and a confidence
        (frames seen, marker size in pixels)."""
        super().on_confirmed(s, img, u, v)
        tel = self.drone.telemetry()
        with self.report_lock:
            entry = self.pending.get(s.marker_id)
            if entry is not None and "pose" not in entry[0]:
                frames = self.detector.confirmer.confirming_frames(s)
                entry[0]["pose"] = {"enu": [round(tel.x, 2), round(tel.y, 2), round(tel.z, 2)],
                                    "heading_deg": round(tel.heading_deg, 1)}
                # Marker size in the image: 2.4 m across (MANUAL) seen from the confirming
                # frame's height with the camera's focal length (pixels).
                from mission.planner import focal_px
                height = frames[-1][3][3] if frames and frames[-1][3] else None
                fx = focal_px(self.cfg["camera_hfov_rad"], img.shape[1])
                entry[0]["confidence"] = {"frames": len(s.frames), "confirming_frames": len(frames),
                                          "marker_px": round(2.4 * fx / height, 1) if height else None}
        if self.team is not None:
            frames = self.detector.confirmer.confirming_frames(s)
            ex = sum(f[1] for f in frames) / len(frames)
            ey = sum(f[2] for f in frames) / len(frames)
            self.team.detection(self.clock(), self.name, s.marker_id, ex, ey, len(frames), (tel.x, tel.y, tel.z))


class SortieRelay(SortieMixin, MissionDrone):
    """A relay (or the failure spare) of the T7r2 mission. Its place (D50): rank r of the n
    relays it counts as working, on the in-fence path from the GCS antenna to the line's west
    end at the shared schedule's position now; its velocity feed-forward is the change of
    that place over time."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.t7_init()
        # Decision 93: the fence guard judges this relay's real stop point more cautiously
        # (station chasing and re-spacing are unplanned moves, often straight at a corridor side).
        gf = self.cfg.get("geofence", {})
        if gf.get("relay_real_decel_mps2"):
            self.gov.fence_real_decel_mps2 = float(gf["relay_real_decel_mps2"])
        self.gov.fence_react_s = float(gf.get("relay_react_s", self.gov.fence_react_s))
        self.source_counts = {"schedule": 0, "plan": 0}
        self.respace = []                        # [(t, n)] each time the relay count changed
        self._last_n = None
        self.near_route = LineSchedule(self.plan.x_near, self.plan.y_turn, *self.plan.route_args)

    def reset_sortie(self):
        self.near_route = LineSchedule(self.plan.x_near, self.plan.y_turn, *self.plan.route_args)
        self._last_n = None
        self._recall_keys = None                 # the count frozen at the last RECALL (decision 64)

    # ----- D50 placement ------------------------------------------------------------------------
    def counted_relays(self, now):
        """The relay keys we count as working now (ourselves included). From our table only:
          * a relay holding its place (CHAIN_STATES) counts while heard within suspect_s
            (D50: act on 1 s of silence, at once, before the GCS confirms);
          * before START, relays still on their way out count too (the line is forming);
          * the GCS's LOST drones never count."""
        keys = {self.index}
        roster = {k: n for k, n in self.relay_names.items() if not self.gone(n, now)}
        if getattr(self, "_stable_count", False) and getattr(self, "_recall_keys", None) is not None:
            # T12-37c: waiting for GO HOME, a STABLE count: the relays frozen at the RECALL minus
            # those the GCS confirmed LOST (and silent): no momentary suspicion. R_COMM 75 batch
            # (e7188515 code): counts flapping 8-5-7 near the radio limit moved the waiting relays
            # about; relays 0 and 4 both took rank 4 of 5 and closed to 17.8 m
            # ... and a relay silent for stable_silent_s (a dead relay: the relays cut off beyond
            # the hole never hear the GCS's LOST; c02 on 41b6818f stalled with "LOST only")
            long_s = float(self.mcfg.get("stable_silent_s", 5.0))

            def alive(k):
                if k == self.index:
                    return True
                if k not in roster:
                    return False
                e = self.table.get(roster[k])
                return e is None or self.silent_for(e, now) <= long_s
            return sorted(k for k in self._recall_keys if alive(k))
        if self.t0 is None:                       # the line is forming: every planned relay
            return sorted(set(roster) | keys)     # counts (on its pad, flying out or here)
        keys = self._counted_after_start(now, keys, roster)
        # After the RECALL the count never grows (decision 64): a spare arriving now would make
        # every relay re-space while the line stops (T7r2 dry run: a relay and the west
        # surveyor came 19.99 m apart). It can still shrink (a relay lost during the stop).
        # T12-37: the frozen set is every relay counted in the last recall_freeze_window_s before
        # the RECALL, not the count at that one instant: failure set c02 (relay killed at the turn,
        # the same second as the RECALL), the chain was broken for a moment, relays suspected each
        # other, and the count froze at 2-3 of 5: the chain stayed 120 m short of the line, every
        # surveyor cut off, no GO HOME ever. Suspicion still removes the dead relay from the set.
        if self.stop_after is None:
            hist = getattr(self, "_count_hist", None)
            if hist is None:
                hist = self._count_hist = []
            hist.append((now, frozenset(keys)))
            w = float(self.mcfg.get("recall_freeze_window_s", 10.0))
            while hist and hist[0][0] < now - w:
                hist.pop(0)
        if self.stop_after is not None:
            if getattr(self, "_recall_keys", None) is None:
                self._recall_keys = self.recall_freeze(keys, getattr(self, "_count_hist", None) or [])
            keys = [k for k in keys if k in self._recall_keys or k == self.index]
        return sorted(keys)

    def _counted_after_start(self, now, keys, roster):
        west = self.plan.westmost
        # The neighbour test runs on the FULL chain: a confirmed-lost relay stays in it as a
        # silent placeholder, so the relay beyond it (cut off while the chain is split) does
        # not look "silent next to a heard neighbour" (T7r2 dry run: the count flapped 3-2-1).
        chain = [GCS] + [self.relay_names[k] for k in sorted(self.relay_names)] + [west]
        sus = self.suspected(chain, now, CHAIN_STATES + ("sweeping",))
        for key, name in roster.items():
            if name == self.name or name in sus:
                continue
            e = self.table.get(name)
            if e is not None and e.state not in CHAIN_STATES and self.silent_for(e, now) <= 1.0:
                continue                          # heard, but not on the chain (flying out, home)
            keys.add(key)
        return keys


    def line_end(self, now, dt=0.0):
        """(x, y) of the line's west end at now + dt: the shared schedule, unless the west-end
        surveyor is heard more than relay_follow_dev_m from it (held up, or catching up): then
        its own position (heartbeat, dead-reckoned). The chain must reach the REAL surveyor
        (radio); in a T7r2 dry run the west surveyor fell 100 m behind the schedule after a
        hold and the schedule-placed relays ended up next to it (19.7 m)."""
        if self.t0 is None:
            return self.plan.x_near, 0.0
        tau = min(max(0.0, now + dt - self.t0), self.stop_tau(self.near_route))
        x, y, *_ = self.near_route.ref(tau)
        dev = self.mcfg.get("relay_follow_dev_m")
        w = self.plan.westmost
        e = self.table.get(w) if dev else None
        if e is not None and e.state in ("sweeping", "stopping", "waiting_home") and now - e.recv_t <= 1.0:
            # its heard position, moved on by the SCHEDULE's own motion from the time it was
            # sent to now + dt (which reverses at the turn rows, unlike its velocity), kept
            # between the turn rows (T7r2 dry run: extrapolating with its velocity gave y = 245,
            # where no in-fence path exists)
            t_sent = min(max(0.0, e.sent_t - self.t0), self.stop_tau(self.near_route))
            ey = e.y + y - self.near_route.ref(t_sent)[1]
            if e.state == "waiting_home":
                ey = e.y
            yt = self.near_route.y_turn
            ey = max(-yt, min(yt, ey))
            if math.hypot(e.x - x, ey - y) > dev:
                return self.plan.x_near, ey
        return x, y

    def relay_target(self, now, exact=False):
        """((x, y, z), (vx, vy), rank, n): our D50 place now and its velocity.
        T7r2 dry runs: the exact place has a velocity JUMP when the line's west end passes
        y = +-20 m (the shortest path switches from straight to bent round the corridor exit):
        a corridor relay moving at 6 m/s must stop at once, the governor brakes at 2.5 m/s^2
        and overshot by 7 m, out of the corridor. So we fly the moving average of our exact
        place over relay_smooth_s (centred, from the shared schedule, so it is known ahead):
        its acceleration stays <= 2.0 m/s^2 over the whole sweep (offline check), it lags the
        exact place by at most a couple of metres, and a point that cut the corridor exit's
        corner is pushed back 5 m inside. The velocity feed-forward is the average's exact
        derivative, (place(t + W/2) - place(t - W/2)) / W: it is k/(n + 1) of the line's
        motion on a straight path (Stage 1 3b.2) and follows the bend otherwise."""
        keys = self.counted_relays(now)
        rank, n = keys.index(self.index), len(keys)
        geo = self.plan.relay_geo
        # T11 Review 1 item 2: column relays may fly on two heights (ColumnGeo's points carry
        # each relay's z); D50's chain is all at geo.alt
        zr = geo.point(self.line_end(now), rank, n)[2]
        W = float(self.mcfg.get("relay_smooth_s", 0.0))
        if W <= 0 or self.t0 is None:
            p = geo.point(self.line_end(now), rank, n)
            h = 0.25
            a = geo.point(self.line_end(now, -h), rank, n)
            b = geo.point(self.line_end(now, h), rank, n)
            v0 = ((b[0] - a[0]) / (2 * h), (b[1] - a[1]) / (2 * h))
            if self.t0 is None:
                return p, v0, rank, n
            x, y, v0 = self.keep_clear_of_suspects(now, keys, p[:2], v0)
            return (x, y, zr), v0, rank, n
        k = 16
        pts = [geo.point(self.line_end(now, -W / 2 + W * i / k), rank, n) for i in range(k + 1)]
        x = sum(q[0] for q in pts) / (k + 1)
        y = sum(q[1] for q in pts) / (k + 1)
        x, y = self.plan.fence.push_inside(x, y)
        v = ((pts[-1][0] - pts[0][0]) / W, (pts[-1][1] - pts[0][1]) / W)
        # Keep clear of suspected relays FIRST: it changes the PLACE; how we get there (below,
        # along the path, never straight round the corridor-exit corner) applies to the changed
        # place too. Decision 75: done last, it replaced the safe lead point by a place round
        # the corner (relay 0 just killed, still only suspected) and the relay flew straight at
        # it - the fence touches that decisions 61, 70, 71 and 73 did not stop.
        x, y, v = self.keep_clear_of_suspects(now, keys, (x, y), v)
        if exact:                             # our place itself (a joining spare, decision 54)
            return (x, y, zr), v, rank, n
        # Re-spacing (a relay lost or joining): a far place is reached ALONG the chain path,
        # never straight across the corridor exit's corner (T7r2 dry run: a straight move
        # from the corridor into the forest hit the fence).
        lead = self.mcfg.get("respace_lead_m", 15.0)
        t = self.drone.telemetry() if hasattr(self, "drone") else None
        # Along the path also when the place is near but the STRAIGHT line to it would pass
        # within respace_fence_m of the fence (T7r2 dry runs, relay 0 killed at a turn: relay 1
        # in the forest 10 m from its new place in the corridor flew straight at it, round the
        # corridor-exit corner, and touched the fence).
        def straight_ok():
            fm = self.mcfg.get("respace_fence_m", 3.0)
            m0 = max(0.5, min(fm, self.plan.fence.depth(t.x, t.y) - 1.0))
            return self.plan.fence.segment_inside((t.x, t.y), (x, y), m0)
        if t is not None and math.hypot(x - t.x, y - t.y) > 1.0 and (math.hypot(x - t.x, y - t.y) > lead
                                                                    or not straight_ok()):
            path = geo.path(self.line_end(now))
            s_me, s_to = _project(path, (t.x, t.y)), _project(path, (x, y))
            s_i = s_me + max(-lead, min(lead, s_to - s_me))
            s_look = s_i                      # the corner check below looks the full lead ahead
            # The STRAIGHT line from us to the lead point must stay respace_fence_m inside the
            # fence (less if we are nearer the edge than that): otherwise the lead point is
            # brought closer along the path until it does. T7r2 dry run (relay 0 killed at a
            # turn): relay 1, in the forest at y = 30, aimed 15 m along the path into the
            # corridor; the straight line cut the corridor-exit corner and it touched the fence.
            fence = self.plan.fence
            m = max(0.5, min(self.mcfg.get("respace_fence_m", 3.0), fence.depth(t.x, t.y) - 1.0))
            if not fence.segment_inside((t.x, t.y), point_at(path, s_i), m):
                # Decision 73: the shortest LEGAL way to the place - over points of the path
                # (every 2 m), the one whose straight line from us
                # keeps the margin and that minimises (straight distance + the rest along the
                # path). Halving the lead point toward our own projection (decision 61) failed
                # when we were far off the path: the projection was itself round the corner.
                best = None
                L = length(path)
                lo, hi = max(0.0, min(s_me, s_to) - 3 * lead), min(L, max(s_me, s_to) + 3 * lead)
                k = lo
                while k <= hi:
                    q = point_at(path, k)
                    dq = math.dist((t.x, t.y), q)
                    if fence.segment_inside((t.x, t.y), q, m):
                        cost = dq + abs(s_to - k)
                        if best is None or cost < best[0]:
                            best = (cost, k, q)
                    k += 2.0
                if best is not None:
                    s_i, q = best[1], best[2]
                    dq = math.dist((t.x, t.y), q)
                    if dq > lead:                    # at most lead along the straight line
                        q = (t.x + (q[0] - t.x) * lead / dq, t.y + (q[1] - t.y) * lead / dq)
                    x, y = q
                else:
                    x, y = fence.push_inside(t.x, t.y, m + 1.0)   # nothing legal: away from the fence
            else:
                x, y = point_at(path, s_i)
            x, y = fence.push_inside(x, y)
            # velocity ALONG the path toward the place: the place's own speed plus a catch-up
            # speed (respace_catchup_mps), at most the ceiling. (T7r2 dry runs: with no speed a
            # relay reached ~6 m/s and never caught up; with the place's own velocity a relay
            # still in the corridor drifted sideways out of it.)
            a = point_at(path, max(0.0, s_i - 1.0))
            b = point_at(path, s_i + 1.0)
            L = math.dist(a, b) or 1.0
            sign = 1.0 if s_to >= s_me else -1.0
            w = min(self.mcfg["speed_ceiling_mps"], math.hypot(*v) + self.mcfg.get("respace_catchup_mps", 5.0))
            # slow where the path turns between us and the next lead point (the corridor exit is
            # a 5 m arc; T7r2 dry run: at 10 m/s a relay slid round it to the fence edge)
            p0, p1 = point_at(path, s_me), point_at(path, s_me + sign * 2.0)
            q0, q1 = point_at(path, s_look - sign * 2.0), point_at(path, s_look)
            d0 = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
            d1 = math.atan2(q1[1] - q0[1], q1[0] - q0[0])
            if abs((d1 - d0 + math.pi) % (2 * math.pi) - math.pi) > math.radians(20):
                w = min(w, self.mcfg.get("respace_corner_mps", 3.0))
            # Direction: from US toward the lead point (it is inside the fence and the straight
            # line to it is kept 3 m inside, decision 61), not the path's own direction: a relay
            # 12 m beside the path flew parallel to it into the corridor-exit corner (dry runs,
            # relay 0 killed at a turn, after decision 61).
            dx, dy = x - t.x, y - t.y
            dl = math.hypot(dx, dy)
            if dl > 1.0:
                v = (w * dx / dl, w * dy / dl)
            else:
                v = (sign * w * (b[0] - a[0]) / L, sign * w * (b[1] - a[1]) / L)
        return (x, y, zr), v, rank, n

    def _suspect_xy(self, key, e, now):
        """Where to keep clear of a suspected relay (decision 90). For the first suspect_fall_s
        of silence: its last heard position (it may be hovering there, or falling: a crashed
        drone falls the 20 m in about 2 s). After that: the place it would fly if it is alive
        with a dead radio - its own schedule place for the relay count it last announced (it
        hears nobody, so it keeps that count) - which moves on with the line. Node dry run
        seed 14 (relay 3 killed at the corridor exit 5 s after sortie 2's START, line in the
        middle): keeping 25 m behind the dead relay's LAST position held relay 2 at the exit
        until the GCS confirmed the loss; the line was then 19 s out of contact. If the relay
        count it announced is not the full chain, its rank is unknown: last position kept."""
        fall = self.mcfg.get("suspect_fall_s")
        n_s = (e.extra or {}).get("chain_n")
        keys_all = sorted(self.relay_names)
        if fall is None or now - e.recv_t < fall or n_s != len(keys_all) or key not in keys_all:
            return (e.x, e.y)
        p = self.plan.relay_geo.point(self.line_end(now), keys_all.index(key), n_s)
        return (p[0], p[1])

    def silent_relay_place(self, n, e, now):
        """Decision 94: the safety hold sees a relay that has been silent for suspect_fall_s at
        the SAME place the re-spacing keeps clear of (decision 90, _suspect_xy): where it would
        fly if alive with a dead radio, moving on with the line. Before, the hold still saw it
        standing at its last heard position. Node dry runs (relay 2 killed at a turn, seeds 505,
        506, 608): relay 4 re-spacing toward the line's far end was held ~4 s 45 m short of the
        dead relay's last position until the GCS confirmed the loss; the line then came onto it
        (a second hold), relay 10 had meanwhile run to its new place, and their hop stretched to
        104 m (R_COMM 100) for up to 2.75 s, 13 s after the kill (limit 10 s at a turn).
        None (= the old rule) while it has been silent less than suspect_fall_s, when it is not
        a relay holding the chain, or when its place is unknown (_suspect_xy keeps the last
        position)."""
        key = next((k for k, nm in self.relay_names.items() if nm == n), None)
        if key is None or e.state not in CHAIN_STATES or self.t0 is None:
            return None
        if self.mcfg.get("suspect_fall_s") is None or now - e.recv_t < self.mcfg["suspect_fall_s"]:
            return None
        try:
            x, y = self._suspect_xy(key, e, now)
            if (x, y) == (e.x, e.y):              # place unknown: the old rule
                return None
            h = 0.5                               # its velocity: the place's own motion
            x1, y1 = self._suspect_xy(key, e, now + h)
        except Exception:                         # never let the estimate break the hold
            return None
        seen = self.__dict__.setdefault("_d94_logged", set())
        if (n, e.sent_t) not in seen and hasattr(self, "log"):   # once per silence, for the report
            seen.add((n, e.sent_t))
            self.log.event(now, "hold_sees_schedule_place", node=self.name, other=n,
                           silent_s=round(now - e.recv_t, 2), xy=[round(x, 1), round(y, 1)],
                           last_xy=[round(e.x, 1), round(e.y, 1)])
        return (x, y, e.z, (x1 - x) / h, (y1 - y) / h, 0.0)

    def keep_clear_of_suspects(self, now, keys, xy, v):
        """Act on suspicion, confirm afterwards (D50) - safely: until a silent relay is confirmed
        LOST by the GCS (and stale), the survivors' places keep R_SAFE + relay_sep_extra_m ALONG
        the path from its last heard position (it may be alive with a dead radio, still flying
        its old place) and from each other (chain.adjust_arcs: every relay computes the same
        whole set, so they stay consistent). T7r2 dry runs: relay 2's new place was 7 m from
        where relay 3 died; moving only relay 2 back let relay 1 run into it (18.3 m)."""
        from mission.chain import adjust_arcs, length, relay_arcs
        clear = self.params["R_SAFE"] + self.mcfg["relay_sep_extra_m"]
        sus = []
        for key, name in self.relay_names.items():
            if key in keys or name == self.name or self.gone(name, now):
                continue
            e = self.table.get(name)
            # Review 1, problem 10: a suspected relay whose LAST heard altitude is well below the
            # working height is falling or down, no obstacle at the chain's height: pass it.
            # (T7r2 dry run, relay 3 killed at the corridor exit 5 s after a START: keeping clear
            # of it left the line ~13 s out of contact.) With our crash kill the radio stops at
            # once, so the last heartbeat is usually still at working height; this helps when a
            # failing drone is still heard while it sinks.
            low = e is not None and e.z < self.plan.relay_geo.alt - self.mcfg.get("suspect_pass_below_m", 8.0)
            if e is not None and e.state in CHAIN_STATES and not low:
                sus.append(self._suspect_xy(key, e, now))
        if not sus:
            return xy[0], xy[1], v
        geo = self.plan.relay_geo
        path = geo.path(self.line_end(now))
        L, s_lo = length(path), geo.s_min(path)
        arcs = relay_arcs(L, len(keys), s_lo)
        adj = adjust_arcs(arcs, [_project(path, q) for q in sus], clear, s_lo)
        if all(abs(p - q) < 1e-6 for p, q in zip(arcs, adj)):
            return xy[0], xy[1], v
        rank = keys.index(self.index)
        x, y = self.plan.fence.push_inside(*point_at(path, max(0.0, adj[rank])))
        return x, y, (0.0, 0.0)

    def on_station(self):
        rate = self.drone.motion.rate_hz
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            if self.t0 is not None:
                self.extra["started"] = True
            if self.stop_after is not None:
                done = self.t0 is None or now - self.t0 >= self.stop_tau(self.near_route) + 1.0
                if done and self.settled():
                    self.step(self.gov.finish())
                    self.set_state("waiting_home")
                    return
            try:
                (x, y, z), (vx, vy), rank, n = self.relay_target(now)
            except PlanError as exc:              # never stop the agent over a geometry error:
                t = self.drone.telemetry()         # hold where we are, log it
                self.log.event(now, "relay_target_error", node=self.name, error=str(exc))
                (x, y, z), (vx, vy), rank, n = (t.x, t.y, t.z), (0.0, 0.0), 0, self._last_n
            if n != self._last_n:
                if self._last_n is not None:
                    self.respace.append((round(now, 2), n))
                    self.log.event(now, "relay_respace", node=self.name, n=n, rank=rank, was=self._last_n)
                self._last_n = n
            self.extra["chain_n"] = n
            self.source_counts["schedule" if self.t0 is not None else "plan"] += 1
            self.send_checked(x, y, z, velocity=(vx, vy, 0.0))
            self._sleep_tick(rate)

    @staticmethod
    def recall_freeze(keys, hist):
        """T12-37: the relay keys frozen at the RECALL: those counted now or at any time in the
        window before it (hist: [(t, frozenset(keys))])."""
        return set(keys).union(*[k for _t, k in hist])

    def hold_chain_waiting(self):
        """T12-37: while we wait for GO HOME ("waiting_home"), keep flying our chain place for the
        relays we count now (the line has stopped, so the place moves only when the count
        changes: a relay lost during the stop, or one counted again). Holding where we stopped
        kept a chain that was re-spacing at the moment of the RECALL short of the line for good
        (failure set c02)."""
        rate = self.drone.motion.rate_hz
        self.counted_relays(self.clock())            # make sure the RECALL's frozen set exists
        self._stable_count = True
        try:
            self._hold_chain_loop(rate)
        finally:
            self._stable_count = False
        self.wait_for(lambda: "home" in self.grants, "GO HOME")

    def _hold_chain_loop(self, rate):
        homing = ("climbing", "merge_wait", "to_pad", "at_gate", "pad_approach", "landing", "landed",
                  "swapping", "ready", "giving_way")
        while not self.stop_event.is_set() and "home" not in self.grants:
            self.poll()
            now = self.clock()
            # ... only until the trickle has begun (any drone heard on its way home): from then
            # on drones leave the chain one by one, and re-counting would move the waiting relays
            # away from the drones still flying home (dry run a7dbfed5: the count fell 5-4-3-2-1,
            # the relays moved off, a dozen drones flying home lost the GCS for 10 s)
            if any(e is not None and e.state in homing and (e.extra or {}).get("sortie") == self.k
                   for e in (self.table.get(n) for n in self.plan.roles if n != self.name)):
                break
            try:
                (x, y, z), (vx, vy), rank, n = self.relay_target(now)
            except PlanError as exc:
                self.log.event(now, "relay_target_error", node=self.name, error=str(exc))
                break
            if n != self._last_n:
                if self._last_n is not None:
                    self.respace.append((round(now, 2), n))
                    self.log.event(now, "relay_respace", node=self.name, n=n, rank=rank, was=self._last_n,
                                   waiting=True)
                self._last_n = n
            self.send_checked(x, y, z, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(rate)

    # ----- replacement (D50) -------------------------------------------------------------------
    def join_chain(self):
        """A spare replacing a lost relay: out along its track at 45 m to the gate, then
        along the chain path (at 45 m, 25 m above the relays) to above its place; "joining"
        (the others now count it and make room); down to 20 m once no other relay is within
        R_SAFE + relay_sep_extra_m sideways of its place."""
        plan, m = self.plan, self.mcfg
        ga = m.get("start_accel_mps2")
        rate = self.drone.motion.rate_hz
        self.set_state("outbound")
        ty = track_y(self.pad, plan.track_m)
        self.fly_leg(self.pad[0], ty, plan.out_alt, start_accel=ga)
        self.fly_leg(plan.gate_x, ty, plan.out_alt, start_accel=ga)
        # From the gate: TRACK our moving place along the chain path at 45 m (relay_target's
        # along-path mode, as a re-spacing relay: lead point, slow at the corridor exit, straight
        # line kept 3 m inside the fence). T7r2 dry run (relay 3 killed in sortie 2): the spare
        # flew a FIXED path to where its place was when it reached the gate; the line had moved
        # on, the spare ended 100 m from everyone (radio contact lost for 3 s) and joined only
        # 82 s later. Announce "joining" only once above the place (the others then make room:
        # announced earlier, the chain had a hole for 2.5 s in a dry run); wait for room; come
        # down while tracking it.
        clear = self.params["R_SAFE"] + m["relay_sep_extra_m"]
        z = plan.out_alt
        t_join = self.clock()
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            (x, y, zr), (vx, vy), _r, _n = self.relay_target(now, exact=True)
            if self.stop_after is not None and self.state != "joining":
                # Recalled before joining: we never became part of the chain. Stop where we
                # are, at 45 m, and wait for GO HOME (the relays keep their count, decision 64).
                self.step(self.gov.finish())
                self.log.event(self.clock(), "replacement_abandoned", node=self.name, key=self.index,
                               replaces=self.replacing)
                self.set_state("waiting_home")
                return False
            if self.stop_after is not None:       # recalled while joining: stop where we are
                break
            if self.state != "joining":
                tt = self.drone.telemetry()
                if math.hypot(tt.x - x, tt.y - y) < 5.0:
                    self.set_state("joining")
                    self.send_checked(x, y, z, velocity=(vx, vy, 0.0))
                else:
                    (lx, ly, _lz), (lvx, lvy), _r, _n = self.relay_target(now)
                    self.send_checked(lx, ly, z, velocity=(lvx, lvy, 0.0))
                self._sleep_tick(rate)
                continue
            room = all(math.hypot(o[0] - x, o[1] - y) >= clear for n, o in self.others(now).items()
                       if abs(o[2] - zr) < 5.0)
            tt = self.drone.telemetry()
            over = math.hypot(tt.x - x, tt.y - y) < 3.0          # above our place (decision 54)
            if (room and over) or z < plan.out_alt - 0.1:
                z = max(zr, z - m["descent_mps"] / rate)
            self.send_checked(x, y, z, velocity=(vx, vy, 0.0 if z in (zr, plan.out_alt) else -m["descent_mps"]))
            if z <= zr and abs(self.drone.telemetry().z - zr) < 1.0:
                break
            self._sleep_tick(rate)
        self.log.event(self.clock(), "relay_joined", node=self.name, key=self.index, replaces=self.replacing,
                       join_s=round(self.clock() - t_join, 2))
        self.set_state("on_station")
        return True
