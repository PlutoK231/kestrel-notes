"""
flight.py - the drone agents of the full mission (task T6a; SPEC 6, 9, 11; D22, D25).

MissionDrone (every drone), MissionSurveyor and MissionRelay. They use ONLY:
their own telemetry (own Drone handle), messages the radio delivered, and the MissionPlan
(mission/mission_plan.py). Other drones' positions come only from the D21 neighbour table.

T6c (D28): every target goes out through ONE speed governor (self.gov, mission/fleet.py:
speed <= the cruise ceiling, acceleration <= accel_mps2). Before each target, a safety
check against every drone in our table (mission/safety.py braking_conflict): if one is
closer than R_SAFE + our braking distance + a margin, the drone BRAKES and logs a
"safety_hold"; the hold ends after min_hold_s when the same check with 2 m more is clear.
Horizontal moves (out, return, queue, to the pad) are continuous smoothed routes
(mission/path.py) on which we also follow the drone ahead from its heartbeats: our speed
is capped so we could always stop R_SAFE + follow_margin_m behind it.

The script of one drone:
  1. Wait for the GCS's "launch" grant (launch groups, D22/D25).
  2. Take off straight up to 45 m. Fly out along its corridor (y = +-30 m at 45 m) to
     above its slot, then descend to 20 m. State "on_station".
  3. Surveyor: wait for START, then fly the shared line schedule. Relay: hold its point on
     the GCS -> westmost-surveyor line (from that surveyor's heartbeats). RECALL: stop at
     the line's next turn point (or at once if the sweep never started). "waiting_home".
  4. HOME (from the GCS, with the stop y and the order along the spine): climb to 70 m
     where it is, then fly along the spine to its own queue point as ONE continuous route
     with rounded corners (T6c; optional: every second drone at 45 m). "holding".
  5. "land" grant: fly at 70 m to above its own pad, fast descent under our own control
     to land_from_m, LAND, wait until disarmed. "landed".

T6g (D31, the calm landing queue): queue moves and flights to the pad at queue_speed_mps
(5 m/s) and queue_accel_mps2 (1.5 m/s^2), through the governor with those limits; queued
drones move up ONE AT A TIME from the front, each only after the drone ahead has finished
its move (its heartbeat carries its queue point and whether it is moving), up to the point
right behind it; nobody moves into queue point 0 until every drone cleared to land is below
queue_zero_clear_below_m (the head waits at point 1, within radio reach).
The safety hold adds a reaction time (hold_reaction_s) at the drone's real speed.

T6h (D32, recall_mode "trickle", the default): steps 4-5 above are replaced. After RECALL
every drone waits at its working position; on the GCS's GO HOME it climbs to 45 m, flies
straight to above its own pad and descends at 5 m/s (trickle_home). Launch legs and the
trip home speed up gently (start_accel_mps2). recall_mode "queue" keeps steps 4-5.
"""

import math
import statistics
import threading
import time

from mission.agents.base import Agent
from mission.fleet import SpeedGovernor
from mission.path import Path, PathFlight, follow_speed_cap
from mission.mission_plan import spine_arc, spine_route_points, spine_point
from mission.radio import GCS
from mission.safety import braking_conflict, separation_conflict
from mission.sweep import LineSchedule, PassResync
from mission.planner import relay_points


def trickle_route(plan, name, xy, mode):
    """T6h: the corner points of the trip home from xy (at recall height) to above our pad.
    straight (D32): just the pad. spine (option): a surveyor east of the line's west end first
    flies along the stopped line to its west end (x_near, its own y: the line stops at one y),
    so it stays over the waiting drones and the relay chain (radio)."""
    pad = tuple(plan.pads[name])
    if mode == "spine" and plan.roles[name][0] == "surveyor" and xy[0] > plan.x_near + 1.0:
        return [(plan.x_near, xy[1]), pad]
    return [pad]


class GiveWay(Exception):
    """T6h (D34 b): raised inside a move of the trip home when this drone must give way to
    `other` (both holding for each other, and `other` was sent home first)."""

    def __init__(self, other, held_s):
        super().__init__(f"give way to {other}")
        self.other, self.held_s = other, held_s


class MissionDrone(Agent):
    def __init__(self, name, stack, plan, cfg, log, drone, params):
        super().__init__(name, stack, plan, cfg, drone.common_time, log)
        self.drone, self.params = drone, params
        self.mcfg, self.fcfg = cfg["mission"], cfg["fleet"]
        self.role, self.index = plan.roles.get(name, ("spare", None))   # T7r2: spares have no role yet
        self.grants = set()
        self.t0 = None
        self.stop_after = None
        self.home = None               # the HOME command payload
        self.land_granted = set()      # every drone the GCS has cleared to land (queue moves up)
        self.queue_j = None            # our current queue point index
        self.reported = set()
        self.holds = 0                 # number of safety holds
        self._hold = None              # [name, start time] while holding (T6c)
        self.extra["hold"] = None      # D34: whom we are holding for, in our heartbeat
        self.give_ways = 0             # D34 b: how often we gave way on the trip home
        self.follow_ticks = 0          # control ticks slowed by the drone ahead (T6c)
        self.brake_accel = cfg["accel_mps2"]   # how hard a hold brakes (T6g: less in the queue)
        self.queue_waits = 0           # T6g: queue moves that had to wait (drone ahead / point 0)
        self._queue_wait = None        # what we are waiting for now (logged once per wait)
        # D28 c: every target this agent sends goes through this one speed governor.
        self.gov = SpeedGovernor.from_config(drone, drone.common_time, cfg)
        # T6e: log every time the governor's leash re-anchors it on the real drone.
        self.gov.log = lambda e: log.event(e.pop("t"), "governor_leash", node=name, **e)

    # ----- own telemetry -----------------------------------------------------------
    def own_position(self):
        t = self.drone.telemetry()
        return (t.x, t.y, t.z)

    def own_velocity(self):
        t = self.drone.telemetry()
        return (t.vx, t.vy, t.vz)

    # ----- messages ----------------------------------------------------------------
    def poll(self):
        for msg in self.messages():
            p = msg.payload
            if msg.type == "REPORTED_LIST":
                self.reported = set(p["ids"])
            elif msg.type != "COMMAND":
                continue
            elif p["cmd"] == "GRANT" and p["what"] == "land":
                self.land_granted |= set(p["to"])
                if self.name in p["to"] and "land" not in self.grants:
                    self.grants.add("land")
                    self.log.event(self.clock(), "grant_received", node=self.name, what="land")
            elif p["cmd"] == "GRANT" and self.name in p["to"] and p["what"] not in self.grants:
                self.grants.add(p["what"])
                self.log.event(self.clock(), "grant_received", node=self.name, what=p["what"])
            elif p["cmd"] == "START" and self.t0 is None:
                self.t0 = p["t0"]
                self.log.event(self.clock(), "start_received", node=self.name, t0=p["t0"])
            elif p["cmd"] == "RECALL" and self.stop_after is None:
                self.stop_after = p["stop_after_t"]
                self.log.event(self.clock(), "recall_received", node=self.name, stop_after_t=p["stop_after_t"])
            elif p["cmd"] == "HOME" and self.home is None and self.name in p["order"]:
                self.home = p
                self.log.event(self.clock(), "home_received", node=self.name, y_stop=p["y_stop"])
            elif p["cmd"] == "SPEED":
                self.on_speed(p)

    def on_speed(self, p):
        """SPEED (D20): cruise p["v"] from line segment p["seg"] on (same for everyone)."""
        sched = getattr(self, "route", None) or getattr(self, "near_route", None)
        if sched is not None and sched.speeds.get(p["seg"]) != p["v"]:
            sched.set_speed(p["seg"], p["v"])
            self.log.event(self.clock(), "speed_received", node=self.name, seg=p["seg"], v=p["v"])

    def wait_for(self, condition, what):
        while not self.stop_event.is_set():
            self.poll()
            if condition():
                return
            self.hover_tick()
            time.sleep(0.05)
        raise RuntimeError(f"stopped while waiting for {what}")

    def hover_tick(self):
        pass

    def step(self, result):
        if not result:
            raise RuntimeError(result.reason)
        return result

    # ----- what we know of the others (D21 table only) ----------------------------------
    def others(self, now, with_velocity=False):
        """Every other drone's position (and velocity) as WE know it (D21 table). Stale
        entries are not moved forward and count as standing still (their velocity may be old)."""
        out = {}
        for n in self.table.names():
            if n == self.name or n == GCS:
                continue
            est = self.table.estimate(n, now)
            if est is None:
                continue
            if est[7]:
                e = self.table.get(n)
                out[n] = (e.x, e.y, e.z, 0.0, 0.0, 0.0)
            else:
                out[n] = tuple(est[:6])
        if with_velocity:
            return out
        return {n: v[:3] for n, v in out.items()}

    def conflict(self, target, quiet=False):
        """T6a's static check of a point (still used, quietly, for the take-off column)."""
        return separation_conflict(target, self.others(self.clock()), self.params["R_SAFE"],
                                   self.mcfg["hold_extra_m"], self.mcfg["parked_min_m"],
                                   self.fcfg["airborne_above_m"], self.plan.in_apron_zone,
                                   current=None if quiet else self.own_position())

    # ----- safety hold (SPEC 11, D28 b, T6c) ------------------------------------------------
    def guard(self, intent_vel):
        """Start, keep or end a safety hold. True while holding (the caller then BRAKES).
        A hold starts when braking_conflict() finds a drone too close for our closing speed;
        it ends only after min_hold_s and when the SAME check, with hold_hysteresis_m more
        distance, is clear (T6b problem 3: no hold / end / hold loop)."""
        m = self.mcfg
        now = self.clock()
        extra = m["hold_hysteresis_m"] if self._hold else 0.0
        others = self.others(now, True)
        if getattr(self, "hold_aware", False):
            # T9 decision T9-17: a drone whose heartbeat says it is HOLDING is braking: take it as
            # stopped, not at its last heard velocity (Review 1 dry run 2: a relay re-spacing at
            # 8 m/s counted on its neighbour "moving away" after that one had stopped; 19.94 m)
            for n, o in list(others.items()):
                e = self.table.get(n)
                if e is not None and (e.extra or {}).get("hold"):
                    others[n] = tuple(o[:3]) + (0.0, 0.0, 0.0)
        # T7r2 decision 89: a drone that is GIVING WAY to us (D34 b; its heartbeat says so) holds
        # still until we are clear, so we keep only R_SAFE + yield_margin_m (+ braking) from it,
        # not the full hold margin. Node dry run seed 3: relay 2 gave way 26 m behind relay 3
        # (could not descend: relay 0 waited below it); relay 3's next leg bent slightly toward
        # it, inside R_SAFE + 3 m, so relay 3 held for ever too (deadlock).
        ahead = MissionDrone._ahead_velocity(self, now)
        if ahead is not None:
            MissionDrone._others_ahead(self, now, others)
        yielders = {n: o for n, o in others.items() if MissionDrone._yields_to_us(self, n)}
        normal = {n: o for n, o in others.items() if n not in yielders}
        cs = []
        for group, margin in ((normal, m["hold_margin_m"]), (yielders, m.get("yield_margin_m", m["hold_margin_m"]))):
            if group:
                c = braking_conflict(self.own_position(), self.own_velocity(), intent_vel, group,
                                     self.params["R_SAFE"], getattr(self, "brake_accel", self.cfg["accel_mps2"]),
                                     margin, m["parked_min_m"], self.fcfg["airborne_above_m"], self.plan.in_apron_zone,
                                     extra, reaction_s=m.get("hold_reaction_s", 0.0),
                                     cpa_horizon_s=getattr(self, "cpa_horizon_s", None),
                                     cpa_margin_m=getattr(self, "cpa_margin_m", 2.0),
                                     own_closing_only=self.state in getattr(self, "own_closing_states", ()),
                                     ahead_vel=ahead,
                                     leg_end=getattr(self, "_leg_end", None) if getattr(self, "hold_leg_end", False) else None)
                if c:
                    cs.append(c)
        c = min(cs, key=lambda c: c[1] - c[2]) if cs else None
        if self._hold is None:
            if c:
                self._hold = [c[0], now]
                self.holds += 1
                self.log.event(now, "safety_hold", node=self.name, other=c[0], distance_m=round(c[1], 2),
                               limit_m=round(c[2], 2), state=self.state,
                               speed_mps=round(self.drone.telemetry().speed, 2))
        elif c:
            self._hold[0] = c[0]
        elif now - self._hold[1] >= m["min_hold_s"]:
            self.log.event(now, "safety_hold_end", node=self.name, other=self._hold[0],
                           held_s=round(now - self._hold[1], 2))
            self._hold = None
        self.extra["hold"] = self._hold[0] if self._hold else None
        MissionDrone.mutual_hold_yield(self, now)
        MissionDrone.check_give_way(self, now)    # (called this way so test stubs work)
        return self._hold is not None

    def _ahead_velocity(self, now):
        """T9 decision T9-56 (off unless the drone sets accel_ahead_s): our velocity one
        reaction time ahead, v + a x accel_ahead_s, with a our acceleration measured from our
        own telemetry over the last >= 0.4 s (its size capped at 2 x accel_mps2). Dry run 47
        (1278 s, 19.68 m): a drone riding home sped up at ~3 m/s^2 toward one slowing down
        ahead of it; the hold judged the speed it had, not the one it would have one reaction
        time later, and fired ~1 s too late."""
        ahead_s = getattr(self, "accel_ahead_s", None)
        if not ahead_s:
            return None
        # T9-178: a mission may limit it to some (role, state) pairs (b025: relays on station only)
        only = getattr(self, "accel_ahead_only", None)
        if only and (getattr(self, "role", None), getattr(self, "state", None)) not in only:
            getattr(self, "_vel_hist", []).clear()           # (no stale history when it comes back on)
            return None
        v = tuple(self.own_velocity())
        hist = getattr(self, "_vel_hist", None)
        if hist is None:
            hist = self._vel_hist = []
        hist.append((now, v))
        while hist and now - hist[0][0] > 1.0:             # (stale: the guard was not running)
            hist.pop(0)
        while len(hist) > 2 and now - hist[1][0] >= 0.4:
            hist.pop(0)
        t0, v0 = hist[0]
        if now - t0 < 0.2:
            return None
        a = [(p - q) / (now - t0) for p, q in zip(v, v0)]
        mag = math.sqrt(sum(c * c for c in a))
        cap = 2.0 * self.cfg["accel_mps2"]
        if mag > cap:
            a = [c * cap / mag for c in a]
        return tuple(p + c * ahead_s for p, c in zip(v, a))

    def _others_ahead(self, now, others):
        """T9-56, the other side: a neighbour's velocity one reaction time ahead at its
        acceleration measured from its heartbeats (heard velocities, >= 0.4 s apart, capped at
        2 x accel_mps2); used in place of its heard velocity when that closes on us faster (a
        drone ahead slowing down). Dry run 51 (schedule 171, 822 s, 19.54 m): a surveyor
        sweeping at 9.6 m/s behind a relay spare that braked onto its place; dry run 53
        (schedule 145, 811 s, 19.76 m): a rider at 10 m/s behind a relieved relay that slowed
        at ~4 m/s^2. Changes `others` in place."""
        ahead_s = self.accel_ahead_s
        cap = 2.0 * self.cfg["accel_mps2"]
        hist = getattr(self, "_nb_hist", None)
        if hist is None:
            hist = self._nb_hist = {}
        me = self.own_position()
        for n, o in list(others.items()):
            e = self.table.get(n)
            if e is None or (e.extra or {}).get("hold"):
                continue                            # (a holding drone already counts as stopped)
            h = hist.setdefault(n, [])
            if not h or e.sent_t > h[-1][0]:
                h.append((e.sent_t, (e.vx, e.vy, e.vz)))
            while h and e.sent_t - h[0][0] > 1.0:
                h.pop(0)
            while len(h) > 2 and e.sent_t - h[1][0] >= 0.4:
                h.pop(0)
            if len(h) < 2 or e.sent_t - h[0][0] < 0.2 or now - e.sent_t > 1.0:
                continue
            dt = e.sent_t - h[0][0]
            a = [(p - q) / dt for p, q in zip(h[-1][1], h[0][1])]
            mag = math.sqrt(sum(c * c for c in a))
            if mag > cap:
                a = [c * cap / mag for c in a]
            v = o[3:6]
            va = tuple(p + c * ahead_s for p, c in zip(v, a))
            dvec = [o[k] - me[k] for k in range(3)]
            dd = math.sqrt(sum(c * c for c in dvec))
            if dd < 1e-6:
                continue
            u = [c / dd for c in dvec]
            if sum(p * q for p, q in zip(u, va)) < sum(p * q for p, q in zip(u, v)):
                others[n] = tuple(o[:3]) + va       # (it moves away from us slower: closing grows)

    def mutual_hold_yield(self, now):
        """Decision 98 (T7r2 lab round 3, BER 1e-4): two drones of a launch pair, flying out side
        by side on their transit tracks (24 m apart), each held for the other at 24.8 m (limit
        25.1: their sideways move to the tracks still closed the gap) and neither ever moved
        again; sortie 2's launch stopped there and the batteries ran out. Outside the trip home
        (where check_give_way decides by trickle order) nothing broke such a tie. Now: held
        for more than mutual_yield_after_s by a drone whose heartbeat says it holds for US, the
        drone with the LATER name (both sides agree) yields: it keeps holding still and says
        so in its heartbeat (yield_to), so the other passes it at R_SAFE + yield_margin_m
        (decision 89). The yield ends with our hold (or when we hold for someone else)."""
        after = self.mcfg.get("mutual_yield_after_s")
        extra = getattr(self, "extra", None)
        if after is None or extra is None or self.state in ("giving_way", "climbing", "to_pad"):
            return
        mine = getattr(self, "_mutual_yield", None)
        if mine is not None and (self._hold is None or self._hold[0] != mine):
            self._mutual_yield = None
            extra["yield_to"] = None
            mine = None
        if self._hold is None or mine is not None or now - self._hold[1] < after:
            return
        other = self._hold[0]
        e = self.table.get(other)
        if e is None or (e.extra or {}).get("hold") != self.name:
            return
        # (T9 decision T9-39: a mission may say who yields - None leaves it to the names)
        prio = self.yield_priority(other, e) if hasattr(self, "yield_priority") else None
        if prio is False or (prio is None and self.name < other):
            return
        self._mutual_yield = other
        self._mutual_yield_t = now                  # (T9-103: when the yield began)
        extra["yield_to"] = other
        self.log.event(now, "mutual_hold_yield", node=self.name, other=other,
                       held_s=round(now - self._hold[1], 2), state=self.state)

    def yield_climb_rate(self, now, z_path):
        """T9-103 (plain bug, a deadlock): simulator shakedown t9-shakedown-3, 150 s: surveyors 0
        and 1 flew out over the pads 22.8 m apart, each holding for the other. Surveyor 1 (the
        later name) yielded (decision 98) and held STILL - but they were already closer than
        surveyor 0's limit even with the yield margin (R_SAFE + buffer + yield_margin_m = 23.5 m),
        and surveyor 0's way out led past surveyor 1, so neither moved again for the whole run
        (7 surveyors never took off). Now a yielder that has yielded for yield_climb_after_s and
        is still held climbs straight up, slowly, at most yield_climb_m above its route height,
        to open the gap in height; only while no OTHER airborne drone is within R_SAFE +
        hold_margin_m of its column up to that height. Returns the climb rate (m/s) to command,
        or None (keep holding still as before). Our own telemetry and heard positions only."""
        after = self.mcfg.get("yield_climb_after_s")
        other = getattr(self, "_mutual_yield", None)
        if after is None or other is None or self._hold is None:
            return None
        if now - getattr(self, "_mutual_yield_t", now) < float(after):
            return None
        t = self.drone.telemetry()
        top = min(z_path + float(self.mcfg.get("yield_climb_m", 12.0)),
                  float(self.cfg.get("geofence", {}).get("z_max", 80.0)) - 6.0)
        lim = self.params["R_SAFE"] + self.mcfg["hold_margin_m"]
        air = self.fcfg["airborne_above_m"]
        rate = float(self.mcfg.get("yield_climb_mps", 1.0))
        down = self.mcfg.get("yield_descend_m")
        if down and top - z_path < 1.0:
            # T9-127 (plain bug, dry batch b014 s2/s4/s5/s7/s8): the route is already at the top
            # height (74 m in the home corridor = z_max - 6), so there was no room to climb and the
            # tie never broke: relay 14 and surveyor 16 held for each other 24 m apart for 2,500 s
            # and the drones queued behind them never landed. Then the yielder steps DOWN instead
            # (at most yield_descend_m below its route height, never below R_SAFE above the
            # airborne threshold), with the same check that its column below is free.
            bottom = max(z_path - float(down), air + self.params["R_SAFE"])
            if t.z <= bottom + 0.3:
                return None
            for n, o in self.others(now, True).items():
                if n == other or o[2] <= air:
                    continue
                zc = min(max(o[2], bottom), t.z)        # (nearest point of our column to it)
                if math.dist((t.x, t.y, zc), o[:3]) < lim:
                    return None
            return -min(rate, t.z - bottom)
        if t.z >= top - 0.3:
            return None
        for n, o in self.others(now, True).items():
            if n == other or o[2] <= air:
                continue
            zc = min(max(o[2], t.z), top)               # (nearest point of our column to it)
            if math.dist((t.x, t.y, zc), o[:3]) < lim:
                return None
        return min(rate, top - t.z)

    def yield_keep_start(self, now, tt_z):
        """T9-161: called each tick a yield step (yield_climb_rate) moves us; remembers whom we
        gave way to, since when, and the height the step has reached (tt_z)."""
        if self.mcfg.get("yield_keep_s") is None:
            return
        other = getattr(self, "_mutual_yield", None)
        k = getattr(self, "_yield_keep", None)
        if k is None or k[0] != other:
            k = self._yield_keep = [other, now, tt_z, getattr(self, "_mutual_yield_t", now)]
        k[2] = tt_z

    def yield_keep(self, now, held):
        """T9-161 (plain bug in T9-103 / T9-127, a live-lock; dry batch b020 s5/s9, from 1,533 s
        to the 4,000 s limit): surveyor 16 gave way to relay 14 in the home corridor and stepped
        down from 74 m to 63 m. The bigger gap ended its hold, the end of the hold ended its
        give-way (decision 98), and its route at once climbed it back up toward 74 m - into the
        same tie. The cycle repeated every ~16 s for 40 minutes; relay 14 never got past, and
        the drones queued behind both ran their batteries out. Now a drone whose step has moved
        it keeps that height and keeps giving way (holds still, its heartbeat says yield_to)
        while the drone it gave way to is heard within R_SAFE + hold_margin_m + yield_keep_m,
        for at most yield_keep_s; then its route goes on. Returns the height to keep, or None.
        Off when mission.yield_keep_s is null. Own telemetry and heard positions only."""
        k = getattr(self, "_yield_keep", None)
        m = self.mcfg
        if k is None or m.get("yield_keep_s") is None:
            return None
        other = k[0]
        e = self.table.get(other) if other else None
        lim = self.params["R_SAFE"] + m["hold_margin_m"] + float(m.get("yield_keep_m", 4.0))
        pos = self.others(now, True).get(other) if e is not None else None
        t = self.drone.telemetry()
        if (pos is None or now - k[1] > float(m["yield_keep_s"])
                or math.dist(pos[:3], (t.x, t.y, t.z)) > lim):
            self.log.event(now, "yield_keep_end", node=self.name, other=other,
                           kept_s=round(now - k[1], 1), z=round(t.z, 1))
            self._yield_keep = None
            return None
        # (we still give way: the other passes us at the yield margin, decision 89; and a new
        # hold for it goes on stepping at once, without a new wait - see yield_climb_rate)
        # (_yields_to_us on the other side needs our heartbeat's "hold" to name it as well: we do
        # hold still for it)
        if self._hold is None or self._hold[0] == other:
            self._mutual_yield = other
            self._mutual_yield_t = k[3]
            self.extra["yield_to"] = other
            if self._hold is None:
                self.extra["hold"] = other
        return k[2]

    def descent_yield_rate(self, now, z_top):
        """T9-146 (plain bug, a deadlock; dry shakedown e006 seed 1, 878 s): drone 4, descending
        onto its pad, and spare 18, leaving at 47 m on a track 21 m beside that pad's column,
        held for each other 24.1 m apart. Drone 4 yielded (decision 98) and held STILL at 55 m -
        but the spare's way led past its column closer than the spare may pass a yielder
        (R_SAFE + buffer + yield_margin_m = 23.5 m at only 8 m of height difference), so neither
        moved again: two more landers queued behind them, the swap that spare was flying to
        never happened and the mission end's first wave ran into its 900 s time-out. The yield
        climb of T9-103 only worked on a horizontal route. Now a yielder held in a DESCENT, for
        yield_climb_after_s, steps back UP its own column (the air it has just come down
        through), slowly, at most yield_climb_m above where it began to step up and never above
        where the descent began (z_top), and only as far as every OTHER airborne drone stays
        R_SAFE + hold_margin_m from the column. On when mission.yield_climb_descent is true;
        never in the formation's own end landing (D63 d: T7r2's rules unchanged there).
        Returns the climb rate (m/s) or None (keep braking). Own telemetry and heard positions only."""
        m = self.mcfg
        after = m.get("yield_climb_after_s")
        other = getattr(self, "_mutual_yield", None)
        if (not m.get("yield_climb_descent") or after is None or other is None or self._hold is None
                or getattr(self, "end_formation", False)):
            self._descent_yield_z0 = None
            return None
        if now - getattr(self, "_mutual_yield_t", now) < float(after):
            return None
        t = self.drone.telemetry()
        if getattr(self, "_descent_yield_z0", None) is None:
            self._descent_yield_z0 = t.z
        # T9-182 (b028 s4, s9: 2 of 12 runs, 935 s): lander 1 yielded to spare 12 leaving at 47 m on
        # a way past its column, stepped up the 12 m allowed (44.8 -> 56.8 m) and stopped there - still
        # within the spare's clearance (10 m above its way), so the spare never left and its surveyor
        # job never began. A descent's yield may climb yield_descent_climb_m (back to where the
        # descent began at most: the approach height, 27 m above the 47 m layer).
        up = m.get("yield_descent_climb_m")
        up = float(m.get("yield_climb_m", 12.0)) if up is None else float(up)
        top = min(self._descent_yield_z0 + up, z_top)
        lim = self.params["R_SAFE"] + m["hold_margin_m"]
        air = self.fcfg["airborne_above_m"]
        for n, o in self.others(now, True).items():
            if n == other or o[2] <= air:
                continue
            h = math.hypot(o[0] - t.x, o[1] - t.y)
            if h >= lim:
                continue
            dz = math.sqrt(lim * lim - h * h)
            if o[2] >= t.z:
                top = min(top, o[2] - dz)           # (it is above our column: stay dz below it)
            # (a drone below us: stepping up only opens that gap)
        if top - t.z < 0.3:
            return None
        return min(float(m.get("yield_climb_mps", 1.0)), top - t.z)

    def _yields_to_us(self, n):
        """True if drone n's last heartbeat says it is giving way to us: decision 89 (D34 b
        give-way) or decision 98 (it yields in a mutual hold: it holds for us and says so)."""
        table = getattr(self, "table", None)
        e = table.get(n) if table is not None else None
        if e is not None and (e.extra or {}).get("home_yield") == self.name:
            return True                       # (T9-33: it waits in the queue home for us)
        if e is None or (e.extra or {}).get("yield_to") != self.name:
            return False
        return e.state == "giving_way" or (e.extra or {}).get("hold") == self.name

    def trickle_rank(self, name):
        """Our place in the trickle order (D32: the spine order reversed), 0 = sent home first."""
        order = list(reversed(self.plan.spine_order))
        return order.index(name) if name in order else len(order)

    def check_give_way(self, now):
        """D34 (b), right of way by departure order. Only on the trip home (climbing, to_pad).
        If we have been holding for more than give_way_after_s for a drone whose heartbeat says
        it is holding for US, and it was sent home before us, we give way (raise GiveWay; the
        trip home catches it). If we were sent first we keep going: the other one gives way."""
        after = self.mcfg.get("give_way_after_s")
        if after is None or self._hold is None or self.state not in ("climbing", "to_pad"):
            return
        if now - self._hold[1] <= after:
            return
        other = self._hold[0]
        e = self.table.get(other)
        if e is None or (e.extra or {}).get("hold") != self.name:
            return
        if self.trickle_rank(self.name) < self.trickle_rank(other):
            return
        held = now - self._hold[1]
        self._hold = None
        self.extra["hold"] = None
        raise GiveWay(other, held)

    def send_checked(self, x, y, z, velocity=None, acceleration=None):
        """Every station-keeping / sweep target: safety hold first (brake if holding), then
        through the speed governor (D28 c). True if the target was sent."""
        intent = velocity if velocity is not None else (0.0, 0.0, 0.0)
        if self.guard(intent):
            self.step(self.gov.brake())
            return False
        self.step(self.gov.send(x, y, z, velocity=velocity, acceleration=acceleration))
        return True

    def settled(self):
        """True when the drone is slow AND the governor no longer commands any velocity. A
        move may end only then: when we stop sending, the autopilot carries on with the last
        velocity we sent (T6c dry run: a climb ended at 70.9 m still commanding +1.6 m/s up,
        and the drone kept climbing to the 80 m geofence while it waited)."""
        t = self.drone.telemetry()
        return (t.speed <= self.fcfg["arrive_speed_mps"]
                and math.sqrt(sum(c * c for c in self.gov.velocity())) <= self.fcfg["settled_cmd_mps"])

    def arrived(self, x, y, z, tol=None):
        t = self.drone.telemetry()
        tol = self.fcfg["arrive_tolerance_m"] if tol is None else tol
        return math.dist((t.x, t.y, t.z), (x, y, z)) <= tol and self.settled()

    # ----- moves ------------------------------------------------------------------------
    def fly_leg(self, x, y, z, tol=None, speed=None, accel=None, start_accel=None):
        """One straight horizontal leg at height z (D19), rest to rest."""
        self.fly_path([(x, y)], z, tol, speed, accel, start_accel)

    def fly_path(self, points, z, tol=None, speed=None, accel=None, start_accel=None):
        """Fly from where we are through `points` to the last one, at height z, as ONE
        continuous smoothed route (D28 a: corners rounded at cruise speed, no stop on the
        way, mission/path.py). Every tick:
          * follow the drone ahead on our path from its heartbeats (follow_cap);
          * the safety hold (guard) brakes us if anyone gets too close anyway;
          * the target goes out through the speed governor.
        speed, accel (T6g, D31 a): a slower cruise and gentler acceleration for this move
        only (the landing queue). The governor gets the same limits, and holds brake at
        `accel` (so the hold distance is computed with it).
        start_accel (T6h, D32 gentle starts): the route speeds up at most this hard; braking
        (holds, the end of the route) keeps the normal acceleration."""
        if speed is not None or accel is not None:
            self.gov.set_limits(speed, accel)
            self.brake_accel = min(self.cfg["accel_mps2"], accel or self.cfg["accel_mps2"])
            try:
                return self._fly_path(points, z, tol, min(speed or 1e9, self.cruise_mps()),
                                      self.brake_accel, start_accel)
            finally:
                self.gov.reset_limits()
                self.brake_accel = self.cfg["accel_mps2"]
        return self._fly_path(points, z, tol, self.cruise_mps(), self.cfg["accel_mps2"], start_accel)

    def cruise_mps(self):
        """The cruise of a horizontal leg: the drone's own (motion.speed_mps), or a faster one set
        by the live planner for a drone in transit (T9 D67 PACE: cruise_now, <= 10.0 m/s)."""
        c = getattr(self, "cruise_now", None)
        cap = float(getattr(self, "cfg", {}).get("speed_limit_mps", 10.0))     # D74 (was 10.0 in code)
        return min(cap, c) if c else self.drone.motion.speed_mps

    def _fly_path(self, points, z, tol, speed, accel, start_accel=None):
        if start_accel is None:
            return self._fly_path_inner(points, z, tol, speed, accel, None)
        self.gov.set_start_accel(start_accel)       # T6h: the governor speeds up gently too
        try:
            return self._fly_path_inner(points, z, tol, speed, accel, start_accel)
        finally:
            self.gov.set_start_accel(None)

    def _fly_path_inner(self, points, z, tol, speed, accel, start_accel):
        t = self.drone.telemetry()
        path = Path([(t.x, t.y)] + [tuple(p) for p in points], speed, self.mcfg["lateral_accel_mps2"])
        flight = PathFlight(path, accel, self.drone.motion.smoothing_s, start_accel_mps2=start_accel)
        ex, ey = path.points[-1]
        rate = self.drone.motion.rate_hz
        last, t_done = self.clock(), None
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            abort = getattr(self, "path_abort", None)
            if abort is not None and abort():
                # T9-131: the caller asked to end this move early (a spare's way out at the RECALL):
                # brake to a stop where we are (at the normal braking rate), then hold there
                while not self.stop_event.is_set():
                    tt = self.drone.telemetry()
                    if math.hypot(tt.vx, tt.vy) < 0.5:
                        break
                    self.step(self.gov.brake())
                    self._sleep_tick(rate)
                    self.poll()
                self.step(self.gov.finish())
                return
            dt, last = max(0.0, now - last), now
            tx, ty = flight.tangent()
            w_int = max(flight.w, 0.5) if not flight.done else 0.0
            held = self.guard((tx * w_int, ty * w_int, 0.0))
            cap = self.follow_cap(path, flight)
            if cap < path.cruise - 0.05:
                self.follow_ticks += 1
            if flight.w < self.fcfg["arrive_speed_mps"]:
                # Slow or stopped (a hold, or the drone ahead): if the drone has run past our
                # point on the path (the autopilot lags when braking), move our point up to
                # it instead of pulling the drone BACK toward whoever is behind us (T6c dry
                # run: a 1.5 m pull-back after a hold closed the gap to the follower).
                tt = self.drone.telemetry()
                flight.s = max(flight.s, min(path.length, path.project((tt.x, tt.y))[0]))
            keep = MissionDrone.yield_keep(self, now, held)
            x, y, vx, vy, ax, ay = flight.step(dt, cap, held or keep is not None)
            up = MissionDrone.yield_climb_rate(self, now, z) if held else None
            if up is None and keep is not None:
                # T9-161: we have stepped out of a tie and the drone we gave way to is still near:
                # hold still at the height we reached (do NOT climb back to the route's height
                # into the same tie); our point on the path stays at the drone, as for a hold
                # (a position hold at the kept height, also while held: the governor's own brake
                # point lagged ~2 m above us after a step and pulled us back up - b020 s5)
                tt = self.drone.telemetry()
                flight.s = min(path.length, path.project((tt.x, tt.y))[0])
                flight.w = 0.0
                self.step(self.gov.send(tt.x, tt.y, keep, velocity=(0.0, 0.0, 0.0)))
                self._sleep_tick(rate)
                continue
            if up is not None:
                MissionDrone.yield_keep_start(self, now, tt_z=self.drone.telemetry().z + up)
            if up is not None:
                # T9-103: a yielder still held climbs straight up out of the tie (see
                # yield_climb_rate); our point on the path stays at the drone, as for a hold
                tt = self.drone.telemetry()
                flight.s = min(path.length, path.project((tt.x, tt.y))[0])
                flight.w = 0.0
                self.step(self.gov.send(tt.x, tt.y, tt.z + up, velocity=(0.0, 0.0, up)))
            elif held and getattr(self, "hold_brakes_governor", False):
                # T7r2 (decision 76): a hold BRAKES the governor itself, and our point on the
                # path stays at the drone (not ahead of it). Sending the path's target while
                # held let the governor's position correction keep the speed up: a surveyor on
                # its way home held at 33.6 m and still flew on at 7 m/s (19.4 m).
                tt = self.drone.telemetry()
                flight.s = min(path.length, path.project((tt.x, tt.y))[0])
                flight.w = min(flight.w, math.hypot(tt.vx, tt.vy))
                self.step(self.gov.brake())
            else:
                self.step(self.gov.send(x, y, z, velocity=(vx, vy, 0.0), acceleration=(ax, ay, 0.0)))
            if flight.done:
                t_done = t_done or now
                if self.arrived(ex, ey, z, tol):
                    self.step(self.gov.finish())
                    return
                if now - t_done > self.fcfg["route_settle_s"]:
                    raise RuntimeError(f"{self.name}: path end ({ex:.0f}, {ey:.0f}) not reached")
            self._sleep_tick(rate)

    def follow_cap(self, path, flight):
        """Owner's addition to D28 b: our speed limit from the nearest drone ahead of us on
        our path (mission/path.py follow_speed_cap), from our D21 table only."""
        m = self.mcfg
        return follow_speed_cap(path, flight.s, self.own_position(), self.others(self.clock(), True),
                                self.params["R_SAFE"], self.brake_accel, m["follow_margin_m"],
                                m["follow_reaction_s"], m["follow_lateral_m"], m["follow_vertical_m"],
                                self.fcfg["airborne_above_m"])

    def climb_yield_rate(self, now, z_bottom):
        """T9-156 (plain bug, a deadlock; dry batch b019 seeds 5, 8, 9 at ~1,970 s): relay 3's drone,
        climbing out of the chain after its GO HOME, and a relieved surveyor passing on the home
        layer (74 m) 21 m beside its column held for each other, 13 m apart in height. The
        climber yielded (T9-39) and held STILL at 61 m - but the other's way led on past its
        column, closer than it may pass a yielder, so neither moved again for 1,290 s: three more
        drones queued behind them, the first wave ran into its 900 s time-out and the batteries
        ran out. The mirror image of T9-146: a yielder held in a CLIMB, for yield_climb_after_s,
        steps back DOWN its own column (the air it has just come up through), slowly, at most
        yield_climb_m below where it began to step down and never below where the climb began
        (z_bottom), and only as far as every OTHER airborne drone stays R_SAFE + hold_margin_m
        from the column. The climb goes on when the hold ends. On when mission.yield_step_down_climb
        is true; never in the formation's own end landing (D63 d). Returns the rate (m/s, negative)
        or None (keep braking). Own telemetry and heard positions only."""
        m = self.mcfg
        after = m.get("yield_climb_after_s")
        other = getattr(self, "_mutual_yield", None)
        if (not m.get("yield_step_down_climb") or after is None or other is None or self._hold is None
                or getattr(self, "end_formation", False)):
            self._climb_yield_z0 = None
            return None
        if now - getattr(self, "_mutual_yield_t", now) < float(after):
            return None
        t = self.drone.telemetry()
        if getattr(self, "_climb_yield_z0", None) is None:
            self._climb_yield_z0 = t.z
        bottom = max(self._climb_yield_z0 - float(m.get("yield_climb_m", 12.0)), z_bottom)
        lim = self.params["R_SAFE"] + m["hold_margin_m"]
        air = self.fcfg["airborne_above_m"]
        for n, o in self.others(now, True).items():
            if n == other or o[2] <= air:
                continue
            h = math.hypot(o[0] - t.x, o[1] - t.y)
            if h >= lim:
                continue
            dz = math.sqrt(lim * lim - h * h)
            if o[2] <= t.z:
                bottom = max(bottom, o[2] + dz)     # (it is below our column: stay dz above it)
            # (a drone above us: stepping down only opens that gap)
        if t.z - bottom < 0.3:
            return None
        return -min(float(m.get("yield_climb_mps", 1.0)), t.z - bottom)

    def vertical(self, z, speed, tol=0.5, accel=None):
        """Climb or descend straight to height z with the target moving at `speed` (our own
        position control, vz feed-forward, through the governor). A hold brakes.
        accel (T6h, D32: the 5 m/s descent over the pad): the target then speeds up and
        SLOWS DOWN at this rate (planned at 80 % of it), and the governor's vertical limits
        are set to (speed, accel) for this move. Without the planned slow-down the governor
        would only start braking at the end height: from 5 m/s at 1.5 m/s^2 that is 8.3 m
        further down, below the ground at 3 m."""
        t0 = self.drone.telemetry()
        self._leg_end = (t0.x, t0.y, z)          # (T9-181: the hold knows where this move stops)
        # T11-13: a climb that ends within mission.top_guard_m of the ceiling (the 1 km world's HOME
        # layer, 78 m under z_max 80) plans its slow-down; without it the climb overshot to 80.3 m
        cfg = getattr(self, "cfg", None) or {}
        mc = cfg.get("mission") or {}
        g = mc.get("top_guard_m")
        if (accel is None and g is not None and z > t0.z + 0.5
                and z >= float(cfg["geofence"]["z_max"]) - float(g)):
            accel = float(mc.get("top_climb_accel_mps2", 1.0))
        try:
            if accel is None:
                return MissionDrone._vertical(self, z, speed, tol, None)
            return MissionDrone._vertical_acc(self, z, speed, tol, accel)
        finally:
            self._leg_end = None

    def _vertical_acc(self, z, speed, tol, accel):
        self.gov.set_vertical_limits(speed, accel)
        self.brake_accel = min(self.cfg["accel_mps2"], accel)     # a hold brakes this gently
        try:
            return MissionDrone._vertical(self, z, speed, tol, accel)
        finally:
            self.gov.reset_limits()
            self.brake_accel = self.cfg["accel_mps2"]

    def _vertical(self, z, speed, tol, accel):
        rate = self.drone.motion.rate_hz
        t = self.drone.telemetry()
        x, y, cur = t.x, t.y, t.z
        z_start = cur                            # (T9-146: a held descent never steps back above this)
        self._descent_yield_z0 = None
        self._climb_yield_z0 = None
        sign = 1.0 if z > cur else -1.0
        last = self.clock()
        w = 0.0 if accel else speed              # the target's own vertical speed now
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            dt, last = now - last, now
            ab = getattr(self, "vertical_abort", None)
            if ab is not None and ab():
                self._vertical_aborted = True            # (T9-185: the caller decides what next)
                self.step(self.gov.brake())
                return
            # T7r2 (22 Nov, node dry run seed 1): already AT the height (z == cur) gave sign -1,
            # so the hold saw an intended 0.5 m/s DESCENT onto a relay waiting 25 m below and held
            # forever (relay 2 after a give-way at 45 m right above relay 0; deadlock). No
            # vertical intent once the target height is reached.
            # T9 dry run 16 (decision T9-35): a hold that catches us a few cm PAST the target (2.94 m
            # on the way down to 3 m) left the intent pointing on down, toward the drones parked
            # on the pads 6 m away (parked limit + hysteresis 7.5 m), and the hold never ended (a
            # relieved relay hovered at 2.9 m for 500 s). No vertical intent once at or past z.
            past = (sign < 0 and cur <= z + 1e-6) or (sign > 0 and cur >= z - 1e-6)
            if self.guard((0.0, 0.0, sign * max(w, 0.5) if not past else 0.0)):
                # (T9-146: a held DESCENT steps back up; T9-156: a held CLIMB steps back down)
                up = (MissionDrone.descent_yield_rate(self, now, z_start) if sign < 0
                      else MissionDrone.climb_yield_rate(self, now, z_start))
                if up is not None:
                    # T9-146: a yielder held in its DESCENT steps back up its own column out of
                    # the tie (see descent_yield_rate); the descent goes on when the hold ends
                    tt = self.drone.telemetry()
                    self.step(self.gov.send(x, y, tt.z + up, velocity=(0.0, 0.0, up)))
                else:
                    self.step(self.gov.brake())
                cur = self.drone.telemetry().z
                w = 0.0 if accel else speed
            else:
                if accel:
                    w = min(speed, w + accel * dt, math.sqrt(2.0 * 0.8 * accel * abs(z - cur)))
                nxt = cur + sign * w * dt
                cur = min(nxt, z) if sign > 0 else max(nxt, z)
                moving = abs(cur - z) > 1e-6
                self.step(self.gov.send(x, y, cur, velocity=(0.0, 0.0, sign * w if moving else 0.0)))
                tt = self.drone.telemetry()
                if not moving and abs(tt.z - z) <= tol and self.settled():
                    self.step(self.gov.finish())
                    return
            self._sleep_tick(rate)

    def _sleep_tick(self, rate):
        end = self.clock() + 1.0 / rate
        while self.clock() < end and not self.stop_event.is_set():
            time.sleep(0.01)

    # ----- the script -----------------------------------------------------------------
    def on_station(self):
        raise NotImplementedError

    def run(self):
        d, plan = self.drone, self.plan
        self.wait_for(lambda: "launch" in self.grants or self.stop_after is not None, "launch grant")
        if "launch" not in self.grants:
            self.set_state("ground")                 # recalled before our launch: stay down
            self._idle()
            return
        # Take-off column must be clear (vertical, over our own pad).
        px, py = plan.pads[self.name]
        logged = False
        while True:
            c = next((c for c in (self.conflict((px, py, h), quiet=True) for h in (5.0, 15.0, 25.0, plan.out_alt)) if c), None)
            if not c:
                break
            if not logged:
                self.holds += 1
                self.log.event(self.clock(), "safety_hold", node=self.name, other=c[0], distance_m=round(c[1], 2),
                               limit_m=c[2], state="before_takeoff")
                logged = True
            self.wait_tick()
        self.set_state("taking_off")
        self.step(d.set_guided())
        self.step(d.arm())
        self.log.event(self.clock(), "takeoff", node=self.name, gps_node=self.name)
        self.step(d.takeoff(plan.out_alt))
        self.step(d.point_camera_down())
        self.set_state("outbound")
        rx, ry = plan.rest_point(self.name)
        cy = plan.corridor_y[self.name]
        t = d.telemetry()
        ga = self.mcfg.get("start_accel_mps2")       # T6h (D32): gentle starts from rest
        self.fly_leg(t.x, cy, plan.out_alt, start_accel=ga)    # out to the corridor
        self.fly_leg(rx, cy, plan.out_alt, start_accel=ga)     # along it
        self.fly_leg(rx, ry, plan.out_alt, start_accel=ga)     # to above the slot
        self.set_state("descending")
        self.vertical(plan.alt, self.mcfg["descent_mps"])
        self.set_state("on_station")
        self.on_station()                            # ends "waiting_home", at rest
        if self.mcfg.get("recall_mode", "queue") == "trickle":
            self.trickle_home()                      # T6h (D32)
        else:
            self.go_home()                           # T6g landing queue (for comparison)
            self.land()
        self._idle()

    def wait_tick(self):
        self.poll()
        time.sleep(0.05)

    def _idle(self):
        while not self.stop_event.is_set():
            self.poll()
            time.sleep(0.2)

    def trickle_home(self):
        """T6h (D32) trickle recall: wait at our working position (20 m, "waiting_home") for
        the GCS's GO HOME (GRANT "home"), then:
          1. climb straight up to recall_alt_m (45 m) where we are ("climbing");
          2. fly STRAIGHT to above our own pad at recall_speed_mps (T6j round 2; null =
             cruise), one smoothed route through the
             governor, speeding up gently (start_accel_mps2) ("to_pad"); following the drone
             ahead and the safety hold stay on as the backup;
          3. descend at recall_descent_mps (5 m/s, speeding up and slowing down at
             recall_descent_accel_mps2) to land_from_m, then LAND ("landing" -> "landed").
        Not at 20 m: there the straight line home runs through the drones still waiting."""
        d, plan, m = self.drone, self.plan, self.mcfg
        self.wait_for(lambda: "home" in self.grants, "GO HOME")
        alt = m["recall_alt_m"]
        wait_z = d.telemetry().z                  # D34 b: where we go back to when giving way
        while True:
            try:
                self.set_state("climbing")
                MissionDrone.lab_stall(self, wait_z)     # T6j lab disturbance (off otherwise)
                self.vertical(alt, m["climb_mps"])
                self.set_state("to_pad")
                t = d.telemetry()
                pts = trickle_route(plan, self.name, (t.x, t.y), m.get("recall_route", "straight"))
                # T6j round 2: at recall_speed_mps (below the cruise: less overshoot when
                # the drone speeds up again after slowing for another drone)
                self.fly_path(pts, alt, tol=self.fcfg["land_align_tolerance_m"] + 0.7,
                              speed=m.get("recall_speed_mps"), start_accel=m.get("start_accel_mps2"))
                break
            except GiveWay as g:
                self.give_way(g.other, g.held_s, wait_z)
        self.set_state("landing")
        self.vertical(plan.land_from_m, m["recall_descent_mps"], accel=m["recall_descent_accel_mps2"])
        self.step(d.set_mode("LAND"))
        self.step(d.wait_disarmed())
        self.log.event(self.clock(), "landed", node=self.name, gps_node=self.name)
        self.set_state("landed")

    def lab_stall(self, wait_z):
        """T6j recall lab disturbance (test profile only): if recall_lab.lab_stall names this
        drone, on its FIRST climb home it climbs at_m metres, then hovers `seconds` (sim s)
        still sending its position, like T6h's drone 11 that was held on its climb."""
        st = self.mcfg.get("lab_stall") if self.mcfg.get("lab_mode") else None
        if not st or st.get("drone") != self.name or getattr(self, "_lab_stalled", False):
            return
        self._lab_stalled = True
        self.vertical(wait_z + float(st.get("at_m", 5.0)), self.mcfg["climb_mps"])
        t = self.drone.telemetry()
        end = self.clock() + float(st["seconds"])
        self.log.event(self.clock(), "lab_stall", node=self.name, seconds=st["seconds"], z=round(t.z, 1))
        while self.clock() < end and not self.stop_event.is_set():
            self.poll()
            self.send_checked(t.x, t.y, t.z, velocity=(0.0, 0.0, 0.0))
            self._sleep_tick(self.drone.motion.rate_hz)

    def give_way(self, other, held_s, wait_z):
        """D34 (b): go back down to the height we waited at (straight down where we are), then
        wait until `other` is recall_clear_rsafe x R_SAFE (40 m) away sideways or has landed
        (its heartbeats only). The trip home then starts again from the climb."""
        m = self.mcfg
        self.give_ways += 1
        t = self.drone.telemetry()
        self.log.event(self.clock(), "give_way", node=self.name, other=other, held_s=round(held_s, 2),
                       z=round(t.z, 1), to_z=round(wait_z, 1), state=self.state)
        extra = getattr(self, "extra", None)
        if extra is not None:
            extra["yield_to"] = other            # decision 89: the other may pass closer (R_SAFE + 1 m)
        self.set_state("giving_way")
        if t.z > wait_z + 0.5:
            self.vertical(wait_z, m["climb_mps"])
        MissionDrone.give_way_side_step(self, other)      # (called this way so test stubs work)
        clear = m["recall_clear_rsafe"] * self.params["R_SAFE"]
        t_wait = self.clock()

        def is_clear():
            e = self.table.get(other)
            if e is None:
                return False
            if e.state == "landed":
                return True
            me = self.drone.telemetry()
            return math.hypot(e.x - me.x, e.y - me.y) >= clear

        try:
            self.wait_for(is_clear, f"{other} {clear:.0f} m clear")
        finally:
            if extra is not None:
                extra["yield_to"] = None
        self.log.event(self.clock(), "give_way_end", node=self.name, other=other,
                       waited_s=round(self.clock() - t_wait, 2))

    def give_way_side_step(self, other):
        """Decision 97 (T7r2 lab round 3, two relays killed): a drone giving way that could not
        go down (give_way_stay) waited at 45 m only 19.8 m sideways from the drone it gave way
        to, which was low and then CLIMBED back to 45 m right beside it (19.98 m, breach). The
        one giving way must not wait inside the other's column: if it is less than
        give_way_side_m sideways from it, it first flies straight away from it (at its own
        height, inside the fence) until it is that far."""
        side = self.mcfg.get("give_way_side_m")
        e = self.table.get(other) if side else None
        if e is None:
            return
        me = self.drone.telemetry()
        dx, dy = me.x - e.x, me.y - e.y
        dh = math.hypot(dx, dy)
        if dh >= side:
            return
        if dh < 1e-3:                         # straight above or below: give_way_height's case
            return
        go = side - dh + 1.0
        tx, ty = me.x + dx / dh * go, me.y + dy / dh * go
        fence = getattr(self.plan, "fence", None)
        if fence is not None:
            tx, ty = fence.push_inside(tx, ty)
        self.log.event(self.clock(), "give_way_side_step", node=self.name, other=other,
                       side_m=round(dh, 1), to=[round(tx, 1), round(ty, 1)])
        self.fly_leg(tx, ty, me.z)

    def go_home(self):
        d, plan = self.drone, self.plan
        self.wait_for(lambda: self.home is not None, "HOME")
        h = self.home
        while self.clock() < h["t_go"] and not self.stop_event.is_set():
            self.hover_tick()
            self.wait_tick()
        self.set_state("climbing")
        j = h["order"].index(self.name)
        z_home = self.home_climb_alt(j)
        self.vertical(z_home, self.mcfg["climb_mps"])
        # Lock-step start along the spine (every drone the same moment, so the order and
        # the gaps along the spine are kept).
        while self.clock() < h["t_spine"] and not self.stop_event.is_set():
            self.wait_tick()
        self.set_state("returning")
        spine = plan.spine(h["y_stop"])
        j = h["order"].index(self.name)
        t = d.telemetry()
        s_from = spine_arc(spine, (t.x, t.y))
        s_to = plan.queue_arc(j)
        pts = spine_route_points(spine, max(s_from, s_to), s_to) if s_from > s_to else [spine_point(spine, s_to)]
        self.fly_path(pts, z_home)                    # ONE continuous route (D28 a)
        if d.telemetry().z < plan.back_alt - 1.0:          # the head: rest of the climb
            self.vertical(plan.back_alt, self.mcfg["climb_mps"])
        self.queue_j = j
        self.extra["queue"], self.extra["queue_moving"] = j, False   # T6g: for the drone behind us
        self.set_state("holding", queue=j)

    def home_climb_alt(self, j):
        """How high to climb where we stopped. Everyone climbs to the return layer (or, with
        alternate layers, every second drone to the 45 m layer), except
        the drone nearest the GCS (queue 0): its link to the GCS antenna (2 m up) must stay
        within home_link_margin x R_COMM, so it climbs only that high and finishes the climb
        at its queue point near the GCS (T6a flight: the relay 75 m out lost the GCS at 70 m)."""
        plan = self.plan
        if j != 0:
            # T6c 3c (optional, off by default): in the final recall every second drone along
            # the spine flies home at the 45 m layer, so neighbours are 25 m apart vertically.
            if self.home and self.home.get("alt_layers") and j % 2 == 1:
                return plan.out_alt
            return plan.back_alt
        t = self.drone.telemetry()
        gx, gy, gz = plan.gcs_xyz
        reach = self.mcfg["home_link_margin"] * self.params["R_COMM"]
        dh = math.hypot(t.x - gx, t.y - gy)
        if dh >= reach:
            return plan.alt
        return max(plan.alt, min(plan.back_alt, gz + math.sqrt(reach * reach - dh * dh)))

    def calm(self):
        """T6g: the D31 calm landing queue (False: the T6e landing, for dry-run comparison)."""
        return bool(self.mcfg.get("calm_landing", False))

    def queue_limits(self):
        """(speed, accel) for queue moves and flights to the pad: D31 a, or None (cruise)."""
        if self.calm():
            return self.mcfg["queue_speed_mps"], self.mcfg["queue_accel_mps2"]
        return None, None

    def queue_target(self, want, queued_ahead):
        """T6g (D31 b, c): the queue point we may move up to now, or (None, why) if we must
        wait. Only from heartbeats (D21 table):
          b) one at a time from the front: we move only when the nearest drone ahead of us
             still in the queue has FINISHED its own move (it reports its queue point and is
             not moving), and only up to the point right behind it;
          c) nobody moves into queue point 0 until every drone cleared to land (and not landed
             yet) is below queue_zero_clear_below_m. Until then the head moves up to point 1.
        Why point 1 (T6g dry runs): with points 0 and 1 empty, the head waiting at point 2 was
        out of radio range of the GCS and of the landing drones (R_COMM 100 m at 70 m up), so
        it never heard them come down and never heard its own land grant: the landing stopped.
        Returns (target, None) or (None, reason)."""
        if queued_ahead:
            lead = queued_ahead[-1]
            e = self.table.get(lead)
            if e is None:
                return None, f"ahead:{lead}"
            if self.clock() - e.sent_t > self.acfg["stale_after_s"]:
                return self.step_toward_silent_lead(lead, e)
            if e.extra.get("queue") is None or e.extra.get("queue_moving"):
                return None, f"ahead:{lead}"
            target = e.extra["queue"] + 1      # right behind it (its own report is exact)
            return (target, None) if target < self.queue_j else (None, f"ahead:{lead}")
        blocker = self.point_zero_blocker()
        if blocker is None:
            return 0, None
        return (1, None) if self.queue_j > 1 else (None, f"point0:{blocker}")

    def step_toward_silent_lead(self, lead, e):
        """T6g: the drone ahead of us has gone silent (no heartbeat for stale_after_s): it has
        moved up out of radio reach (two or more empty points between us: 105 m > R_COMM).
        Waiting for "it has finished" would then wait for ever (T6g dry runs). A queued drone
        only moves forward, so where we last heard it is the closest it can be: we move up
        ONE point if that point is at least one queue spacing from there. Point 0 still needs
        the D31 c gate. Returns (target, None) or (None, reason)."""
        target = self.queue_j - 1
        if target < 0:
            return None, f"silent:{lead}"
        spine = self.plan.spine(self.home["y_stop"])
        tx, ty = spine_point(spine, self.plan.queue_arc(target))
        if math.hypot(tx - e.x, ty - e.y) < self.plan.queue_spacing_m - 1.0:
            return None, f"silent:{lead}"
        if target == 0 and self.point_zero_blocker() is not None:
            return None, f"silent:{lead}"
        return target, None

    def note_leavers(self):
        """T6g: a drone we hear flying to its pad, landing or landed has been cleared to land,
        even if its grant never reached us (we were out of radio reach of the GCS)."""
        for n in self.home["order"]:
            e = self.table.get(n)
            if e is not None and e.state in ("to_pad", "landing", "landed"):
                self.land_granted.add(n)

    def point_zero_blocker(self):
        """D31 c: the first drone cleared to land (not landed yet) that is not yet below
        queue_zero_clear_below_m, or None. A drone in its own descent ("landing": our
        controlled 3 m/s descent over its pad) whose heartbeats stopped reaching us is
        dead-reckoned (D21: last height + vertical speed x age) rather than taken as frozen
        where we last heard it; anyone else counts at its last heard height."""
        below, now = self.mcfg["queue_zero_clear_below_m"], self.clock()
        for n in sorted(self.land_granted):
            e = self.table.get(n)
            if e is None:
                return n
            if e.state == "landed":
                continue
            z = e.z
            if e.state == "landing":
                est = self.table.estimate(n, now)
                z = min(z, est[2]) if est is not None else z
            if z >= below:
                return n
        return None

    def move_up_queue(self):
        """While holding: every drone ahead of us that has been cleared to land frees a
        queue point, so we move up. Keeps the head of the queue near the GCS (radio).
        T6e landing: all holding drones get the same grant at the same moment and move
        together. T6g (D31): one at a time from the front, slow and gentle, and queue point
        0 only once the landing group is low (queue_target)."""
        if self.queue_j is None or "land" in self.grants or self.home is None:
            return
        if self.calm():
            self.note_leavers()
        order = self.home["order"]
        ahead = order[:order.index(self.name)]
        queued_ahead = [n for n in ahead if n not in self.land_granted]
        want = len(queued_ahead)
        if want >= self.queue_j and not (self.calm() and queued_ahead):
            return
        if self.calm():
            target, why = self.queue_target(want, queued_ahead)
            if target is None:
                if self._queue_wait != why:
                    self._queue_wait = why
                    self.queue_waits += 1
                    self.log.event(self.clock(), "queue_wait", node=self.name, frm=self.queue_j, to=want,
                                   reason=why)
                return
            self._queue_wait = None
            want = target
        spine = self.plan.spine(self.home["y_stop"])
        t = self.drone.telemetry()
        s_from, s_to = spine_arc(spine, (t.x, t.y)), self.plan.queue_arc(want)
        self.log.event(self.clock(), "queue_move", node=self.name, frm=self.queue_j, to=want)
        self.extra["queue_moving"] = True
        speed, accel = self.queue_limits()
        self.fly_path(spine_route_points(spine, s_from, s_to)[1:], self.plan.back_alt, speed=speed, accel=accel)
        self.queue_j = want
        self.extra["queue"], self.extra["queue_moving"] = want, False

    def hover_tick(self):
        if self.state == "holding":
            self.move_up_queue()

    def land(self):
        d, plan = self.drone, self.plan
        self.wait_for(lambda: "land" in self.grants, "land grant")
        self.set_state("to_pad")
        # We are at the head of the queue: nobody ahead, fly at 70 m straight over our pad.
        px, py = plan.pads[self.name]
        self.extra["queue"], self.extra["queue_moving"] = None, False     # left the queue
        speed, accel = self.queue_limits()                                # T6g (D31 a)
        self.fly_leg(px, py, plan.back_alt, tol=self.fcfg["land_align_tolerance_m"] + 0.7,
                     speed=speed, accel=accel)
        self.set_state("landing")
        self.vertical(plan.land_from_m, self.mcfg["descent_mps"])
        self.step(d.set_mode("LAND"))
        self.step(d.wait_disarmed())
        self.log.event(self.clock(), "landed", node=self.name, gps_node=self.name)
        self.set_state("landed")

    # ----- for subclasses -----------------------------------------------------------------
    def stop_tau(self, route):
        if self.stop_after is None:
            return route.duration
        after = self.stop_after - self.t0
        later = [s for s in route.starts if s >= after]
        return later[0] if later else route.duration

    def send_report(self, payload, size):
        return self.stack.send("POI_REPORT", GCS, payload, size)


class MissionSurveyor(MissionDrone):
    """Slot i of the line: the shared line schedule at its own x (SPEC 4.3, 9).

    T6b: it also looks for markers in its OWN camera (mission/detect.py). A confirmed
    sighting (SPEC 7: >= 3 frames within 1 s) becomes a POI_REPORT with both images
    (128 x 128 crop and the whole frame at 320 x 240), sent reliably to the GCS through
    the radio. It is re-sent every report_resend_s until the GCS's REPORTED_LIST has the
    id, and never sent for an id already on that list."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.x = self.plan.lane_x[self.index]
        self.route = LineSchedule(self.x, self.plan.y_turn, *self.plan.route_args)
        self.peaks = {}                # segment -> our own peak horizontal speed (telemetry)
        # D29 (b), T6d: every pass starts from where we really are; lag won back slowly
        self.resync = PassResync(self.mcfg["catchup_mps"])
        self.turn_lags = []            # [segment, lag at its turn (m)] for the run summary
        self.detector = None           # CameraDetector, attached by run.py (None: no camera)
        self.pending = {}              # marker id -> [payload, last send time, sends]
        self.report_lock = threading.Lock()   # camera thread adds, agent thread sends
        self.report_counts = {"confirmed": 0, "reports": 0, "skipped_already_reported": 0,
                              "skipped_already_pending": 0, "sends": 0}

    # ----- camera (T6b) -------------------------------------------------------------
    def attach_camera(self, node, valid_ids, callback_group=None):
        """Subscribe to our own camera topic (from the manifest). Detection runs only while
        we sweep (set_state below switches it on and off)."""
        from mission.detect import CameraDetector
        self.detector = CameraDetector(node, self.drone, self.cfg["detect"], self.cfg["camera_hfov_rad"],
                                       valid_ids, self.on_confirmed, self.on_sighting_closed,
                                       callback_group=callback_group)

    def set_state(self, state, **info):
        super().set_state(state, **info)
        if self.detector is not None:
            if state == "sweeping":
                self.detector.active = True
            elif state == "waiting_home":
                self.detector.finish()

    def camera_to_common(self, t_cam):
        """A camera frame time -> our common clock: minus the measured camera-vs-autopilot
        offset (about 0.06 s, CLAUDE.md rule 11), minus this drone's start-up clock offset."""
        off = self.detector.clock_offset if self.detector else 0.0
        return t_cam - off - self.drone.clock_offset_s

    def on_confirmed(self, s, img, u, v):
        """Camera thread: a sighting was just confirmed. Builds the report and queues it."""
        from mission.detect import make_report_images
        dcfg = self.cfg["detect"]
        frames = self.detector.confirmer.confirming_frames(s)
        est_x = statistics.mean(f[1] for f in frames)        # average over the confirming frames
        est_y = statistics.mean(f[2] for f in frames)
        first_t = self.camera_to_common(frames[0][0])
        confirm_t = self.camera_to_common(s.frames[s.confirmed_at][0])
        tel = self.drone.telemetry()
        mid = s.marker_id
        with self.report_lock:
            self.report_counts["confirmed"] += 1
            if mid in self.reported:
                action = "skip_already_reported"
                self.report_counts["skipped_already_reported"] += 1
            elif mid in self.pending:
                action = "skip_already_pending"
                self.report_counts["skipped_already_pending"] += 1
            else:
                action = "report"
                crop, frame = make_report_images(img, u, v, dcfg["crop_px"], dcfg["report_frame_px"],
                                                 dcfg["jpeg_quality"])
                payload = {"id": mid, "x": est_x, "y": est_y, "detect_t": first_t, "confirm_t": confirm_t,
                           "drone": self.name, "detect_gps_s": self.drone.gps_time_now(),
                           "n_frames": len(frames), "crop": crop, "frame": frame}
                self.pending[mid] = [payload, None, 0]
                self.report_counts["reports"] += 1
        self.log.row("detections", gps_node=self.name, t_common_s=self.clock(), drone=self.name, marker_id=mid,
                     first_frame_t=first_t, confirm_t=confirm_t, n_frames=len(frames), est_x=est_x, est_y=est_y,
                     drone_x=tel.x, drone_y=tel.y, drone_z=tel.z,
                     camera_offset_s=self.detector.clock_offset, action=action)
        self.log.event(self.clock(), "marker_confirmed", node=self.name, marker_id=mid, action=action,
                       est_x=round(est_x, 2), est_y=round(est_y, 2), confirm_t=round(confirm_t, 3))

    def on_sighting_closed(self, s):
        est = s.frames[-1]
        self.log.row("sightings", gps_node=self.name, t_common_s=self.clock(), drone=self.name,
                     marker_id=s.marker_id, start_t=self.camera_to_common(s.frames[0][0]),
                     end_t=self.camera_to_common(s.last_t), n_frames=len(s.frames),
                     confirmed=int(s.confirmed_at is not None), est_x=est[1], est_y=est[2])

    def poll(self):
        """Messages as usual, then (re-)send any report not yet on the GCS's list. poll() runs
        in every wait and move, so reports keep going out after the sweep too."""
        super().poll()
        self.resend_reports(self.clock())

    def resend_reports(self, now):
        if not self.pending:
            return
        size0 = self.cfg["radio"]["size_bytes"]["POI_REPORT_FIELDS"]
        with self.report_lock:
            for mid in list(self.pending):
                if mid in self.reported:                     # the GCS has it: stop
                    del self.pending[mid]
                    continue
                payload, last, sends = self.pending[mid]
                if last is not None and now - last < self.acfg["report_resend_s"]:
                    continue
                size = size0 + len(payload["crop"]) + len(payload["frame"])
                msg_id = self.send_report(payload, size)
                self.pending[mid] = [payload, now, sends + 1]
                self.report_counts["sends"] += 1
                self.log.event(now, "report_sent", node=self.name, report_id=mid, msg_id=msg_id,
                               send=sends + 1, bytes=size, gps_node=self.name)

    def on_turn(self, seg, now):
        """D29 (b): a turn point (the start of schedule segment `seg`, including the very
        first pass). Measure how far we are behind the shared schedule along the new pass,
        start our command from our own position and velocity (governor re-anchor), and log
        the lag. The lag is then won back at most catchup_mps faster than cruise."""
        t = self.drone.telemetry()
        sg = self.route.segments[seg]
        sx, sy = sg.start                       # the schedule is at rest here at the turn
        lag = self.resync.anchor(seg, sg.start, sg.end, (sx, sy), (t.x, t.y))
        moved = self.gov.reanchor()
        self.turn_lags.append([seg, round(lag, 3)])
        self.extra["turn_lag"] = round(lag, 3)
        self.log.event(now, "turn_lag", node=self.name, seg=seg, lag_m=round(lag, 3),
                       cross_m=round(abs((t.x - sx) * self.resync.dir[1] - (t.y - sy) * self.resync.dir[0]), 3),
                       speed_mps=round(t.speed, 3), cmd_moved_m=round(moved, 3))

    def stop_point(self, x, y):
        """Where we stop when the line stops at (x, y) (T6: exactly there; T7r2 overrides)."""
        return x, y

    def on_station(self):
        d, alt = self.drone, self.plan.alt
        rate = d.motion.rate_hz
        self._last_sweep_t = None
        self.wait_for(lambda: self.t0 is not None or self.stop_after is not None, "START")
        if self.t0 is None:                        # recalled before START: already at rest
            self.set_state("waiting_home", x=round(self.x, 2), y=0.0)
            return
        if self.mcfg.get("lab_mode"):
            return self.lab_to_turn()
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            if now < self.t0:
                time.sleep(0.02)
                continue
            if self.state == "on_station":
                self.set_state("sweeping")
            if self.stop_after is not None and self.state == "sweeping":
                self.set_state("stopping", stop_tau=round(self.stop_tau(self.route), 3))
            tau, end = now - self.t0, self.stop_tau(self.route)
            if tau >= end:
                x, y, *_ = self.route.ref(end)
                x, y = self.stop_point(x, y)
                self.send_checked(x, y, alt, velocity=(0.0, 0.0, 0.0))
                if self.settled():
                    self.step(self.gov.finish())
                    self.set_state("waiting_home", x=round(x, 2), y=round(y, 2))
                    return
            else:
                x, y, vx, vy, ax, ay, seg, _c = self.route.ref(tau)
                if seg != self.resync.seg:
                    self.on_turn(seg, now)
                    dt = 0.0
                else:
                    dt = max(0.0, now - self._last_sweep_t)
                self._last_sweep_t = now
                x, y, vx, vy, ax, ay = self.resync.target(x, y, vx, vy, ax, ay, dt)
                self.send_checked(x, y, alt, velocity=(vx, vy, 0.0), acceleration=(ax, ay, 0.0))
                # Speed loop (D20): our own peak speed on this segment, from our telemetry.
                sp = d.telemetry().speed
                self.peaks[seg] = max(self.peaks.get(seg, 0.0), sp)
                done = [k for k in self.peaks if k < seg]
                self.extra["peaks"] = {str(k): round(self.peaks[k], 3) for k in sorted(done)[-3:]}
            self._sleep_tick(rate)


    def lab_to_turn(self):
        """T6j recall lab (a test profile): at START fly straight to our own spot at the chosen
        turn point (x, +-y_turn) at survey height, as the line would stop there, report
        "lab_at_turn", and wait for RECALL. Then "waiting_home" as after a real sweep."""
        y = self.plan.y_turn * (1.0 if self.mcfg.get("lab_turn", "south") == "north" else -1.0)
        self.wait_for(lambda: self.clock() >= self.t0, "t0")
        self.set_state("sweeping")                  # the GCS's START check
        self.fly_leg(self.x, y, self.plan.alt, start_accel=self.mcfg.get("start_accel_mps2"))
        self.set_state("lab_at_turn", x=round(self.x, 2), y=round(y, 2))
        self.wait_for(lambda: self.stop_after is not None, "RECALL")
        self.set_state("waiting_home", x=round(self.x, 2), y=round(y, 2))


class MissionRelay(MissionDrone):
    """Relay k of n at fraction k/(n+1) from the GCS to the westmost surveyor, which it
    knows ONLY from that surveyor's heartbeats (or the shared schedule if they are stale).
    Its state stays "on_station" while the line sweeps (T5b review)."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.frac = (self.index + 1) / (self.plan.n_relays + 1)
        self.near_route = LineSchedule(self.plan.x_near, self.plan.y_turn, *self.plan.route_args)
        self.source_counts = {"heartbeat": 0, "schedule": 0, "plan": 0}

    def near_estimate(self, now):
        est = self.table.estimate(self.plan.westmost, now)
        e = self.table.get(self.plan.westmost)
        # Only once that surveyor is on its slot (before, it is on its pad or flying out).
        if est is not None and not est[7] and e.state in ("on_station", "sweeping", "stopping", "waiting_home",
                                                          "lab_at_turn"):   # T6j recall lab
            return est[0], est[1], est[3], est[4], "heartbeat"
        if self.t0 is not None and now >= self.t0:
            x, y, vx, vy, *_ = self.near_route.ref(min(now - self.t0, self.stop_tau(self.near_route)))
            return x, y, vx, vy, "schedule"
        return self.plan.x_near, 0.0, 0.0, 0.0, "plan"

    def on_station(self):
        d, alt = self.drone, self.plan.alt
        gx, gy, _ = self.plan.gcs_xyz
        rate = d.motion.rate_hz
        while not self.stop_event.is_set():
            self.poll()
            now = self.clock()
            if self.t0 is not None:
                self.extra["started"] = True
            if self.stop_after is not None:
                done = (self.t0 is None or self.mcfg.get("lab_mode")       # T6j lab: no sweep schedule
                        or now - self.t0 >= self.stop_tau(self.near_route) + 1.0)
                if done and self.settled():
                    self.step(self.gov.finish())
                    self.set_state("waiting_home", sources=dict(self.source_counts))
                    return
            px, py, pvx, pvy, src = self.near_estimate(now)
            self.source_counts[src] += 1
            tx, ty = gx + self.frac * (px - gx), gy + self.frac * (py - gy)
            self.send_checked(tx, ty, alt, velocity=(self.frac * pvx, self.frac * pvy, 0.0))
            self._sleep_tick(rate)
