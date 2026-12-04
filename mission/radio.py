"""
radio.py - our software radio, the communication model (SPEC section 8, task T5).

Every message between drones and the GCS goes through this file. It has two parts:

  * Medium      plays the role of PHYSICS. It is the ONLY code in mission/ that may
                call Fleet.positions_for_radio() (CLAUDE.md rule 12). It uses those true
                positions for one thing: deciding which links are up (3D distance
                <= R_COMM). It decides whether each fragment survives (bit errors plus
                an extra loss probability) and when it arrives (hop latency + bits /
                data rate). It never puts a position into a message.
  * NodeStack   one per node (each drone and the GCS). It is that node's radio
                software: splitting messages into fragments, ACK and retransmit,
                choosing the next hop, flooding. It knows only what the node itself
                knows: which nodes it heard directly (its neighbours) and the positions
                its agent learned from heartbeats (position_of callback).

Time: everything runs on ONE simulated clock (the mission's common, offset-corrected
clock, SPEC 2). Medium.advance(now) is called at tick_hz (20 Hz sim time); it applies
any parameter change, rebuilds the link table from the positions at `now`, then runs
every radio event (transmission ends, ACK timeouts) up to `now` in time order. So the
radio's timing does not depend on the tick: a fragment that arrives between two ticks
is forwarded at its own arrival time.

Simplifications (to state in the technical report, SPEC 8.2): links do not interfere
with each other; each direction of each link has its own capacity (a fragment waits
only for earlier fragments on the same link); link state is updated 20 times per sim
second, and a fragment's fate is decided when it is put on the air.

T7r2 (D47) distance-dependent link quality: on top of the bit errors and the extra loss,
every fragment on a hop of 3D length d is lost with probability p(d) (distance_loss()):
0 up to dist_loss_start x R_COMM; rising linearly to dist_loss_p_edge at dist_loss_edge x
R_COMM; rising linearly again to 1.0 at R_COMM; no link beyond R_COMM. Defaults 0.85 /
0.95 / 0.30 (mission.yaml); all three are live parameters (control panel). Logged as
result "distance" (lost.distance in summary.json).
T7r2 (D50) kill switch: Medium.kill(name) switches one node's radio off for good (no link
to or from it). Used by the per-drone kill switch (panel, scenario files).

Message delivery (SPEC 8.3):
  * unicast (POI_REPORT): per-hop ACK, retransmit after ack_timeout_s, retry until
    delivered. Delivered later than its deadline -> logged as late (still delivered).
    Next hop: the chain neighbour toward the GCS if it is a current neighbour, else
    the neighbour that is closest to the destination and closer than we are (greedy).
  * flood (HEARTBEAT, REPORTED_LIST, START, RECALL, GRANT): sent to every node in range;
    each node delivers it once and forwards it once (origin + sequence number).
"""

import collections
import heapq
import itertools
import math
import random
import threading
from dataclasses import dataclass, field

# Parameters that may be changed while the radio runs (set_param), with allowed ranges.
LIVE_PARAMS = {
    "ber": (0.0, 1.0),            # bit error rate
    "extra_loss": (0.0, 1.0),     # extra packet-loss probability per fragment
    "r_comm": (0.0, 1e6),         # radio range, metres (starts from test/params.yaml)
    "rate_bps": (1.0, 1e12),      # data rate, bits per second
    "hop_latency_s": (0.0, 60.0), # fixed delay per hop, seconds
    # T7r2 (D47): distance loss, as fractions of R_COMM (so they scale when R_COMM changes)
    "dist_loss_start": (0.0, 1.0),   # no distance loss up to this x R_COMM
    "dist_loss_edge": (0.0, 1.0),    # loss reaches dist_loss_p_edge at this x R_COMM ...
    "dist_loss_p_edge": (0.0, 1.0),  # ... and then rises linearly to 1.0 at R_COMM
}

GCS = "GCS"   # the GCS node's name


def packet_error_rate(ber, nbytes):
    """SPEC 8.2: chance that a fragment of nbytes has at least one bit error,
    PER = 1 - (1 - BER) ** (8 * nbytes)."""
    if ber >= 1.0:
        return 1.0
    return 1.0 - (1.0 - ber) ** (8 * nbytes)


def distance_loss(d, r_comm, start, edge, p_edge):
    """D47: extra loss probability of one fragment on a hop of 3D length d (m).
    0 up to start x R_COMM; linear to p_edge at edge x R_COMM; linear to 1.0 at R_COMM;
    1.0 beyond (there is no link there anyway). start <= edge <= 1 is assumed; if a live
    change makes edge < start, edge is taken as start (a step to p_edge)."""
    r0, r1 = start * r_comm, max(edge, start) * r_comm
    if d <= r0:
        return 0.0
    if d >= r_comm:
        return 1.0
    if d <= r1:
        return p_edge * (d - r0) / (r1 - r0) if r1 > r0 else p_edge
    return p_edge + (1.0 - p_edge) * (d - r1) / (r_comm - r1) if r_comm > r1 else 1.0


@dataclass
class Message:
    """One message as the application sees it."""
    type: str                 # HEARTBEAT, POI_REPORT, REPORTED_LIST, COMMAND, ...
    src: str                  # the node that created it
    dst: str                  # destination node, or None for a flood (everyone)
    payload: object           # any Python object (the radio only counts its size)
    size: int                 # payload bytes
    created: float            # sim time it was handed to the radio
    deadline_s: float         # "late" if delivered more than this after created
    msg_id: str = ""          # unique: "<src>:<number>"
    seq: int = 0              # origin's sequence number (floods)
    give_up_s: float = None   # T10: a unicast no longer retried (anywhere) this long after created
    # T11 item 6 (LOGGING.md: a report lists the drones that relayed it, in relay order): every
    # node that passes a unicast on appends its name, as a real relay would stamp the packet
    # header (the receiver reads it from the message, nothing else)
    route: list = field(default_factory=list)


@dataclass
class Fragment:
    msg: Message
    index: int                # 0 .. count-1
    count: int
    nbytes: int               # bytes on the air, header included
    kind: str = "data"        # "data" or "ack"
    attempt: int = 1


@dataclass
class _Pending:
    """A unicast fragment this node sent and is waiting to see ACKed."""
    frag: Fragment
    next_hop: str = None
    attempts: int = 0
    frm: str = None           # T12-65: the node that handed us this fragment (never handed straight back)


@dataclass
class _Stats:
    sent: int = 0             # fragment transmissions (one per hop per receiver)
    delivered: int = 0
    lost: dict = field(default_factory=lambda: {"ber": 0, "extra": 0, "no_link": 0, "distance": 0})


class Medium:
    """The physics of the radio: links, losses, delays. One per mission."""

    RECENT_S = 10.0                       # window of recent_delivery() (control panel display)

    def __init__(self, fleet, fixed_nodes, cfg_radio, r_comm, clock, seed=0, log=None, log_every_s=None):
        """fleet: anything with positions_for_radio() -> {name: (x, y, z)} (the drones);
        fixed_nodes: {name: (x, y, z)} for nodes that never move (the GCS antenna);
        cfg_radio: the 'radio' block of mission.yaml; r_comm: from test/params.yaml;
        clock(): the common sim clock; log: a logs.RunLog (or None in tests)."""
        self._fleet = fleet
        self._fixed = dict(fixed_nodes)
        self.cfg = cfg_radio
        self.params = {"ber": float(cfg_radio["ber"]), "extra_loss": float(cfg_radio["extra_loss"]),
                       "r_comm": float(r_comm), "rate_bps": float(cfg_radio["rate_bps"]),
                       "hop_latency_s": float(cfg_radio["hop_latency_s"]),
                       "dist_loss_start": float(cfg_radio.get("dist_loss_start", 1.0)),
                       "dist_loss_edge": float(cfg_radio.get("dist_loss_edge", 1.0)),
                       "dist_loss_p_edge": float(cfg_radio.get("dist_loss_p_edge", 0.0))}
        self.killed = set()               # T7r2 (D50): nodes whose radio is switched off
        self.clock = clock
        self.log = log
        self.log_every_s = log_every_s    # links.csv / connectivity.csv period (sim s)
        self._next_link_log = None
        self.rng = random.Random(seed)
        self.lock = threading.RLock()     # one lock for the medium and every stack
        self.stacks = {}                  # name -> NodeStack
        self.now = None                   # sim time of the last advance()
        self.positions = {}               # name -> (x, y, z), true, at self.now
        self.links = set()                # frozenset({a, b}) for every link that is up
        self.muted = {}                   # name -> sim time its radio is back (mute, test harness)
        self._events = []                 # heap of (time, order, function)
        self._order = itertools.count()
        self._busy = {}                   # (from, to) -> time the link is free again
        self._pending_params = []         # [(name, value)] applied at the next tick
        self.stats = {}                   # message type -> _Stats (fragments)
        self._recent = collections.deque()  # (send time, delivered?) of the last RECENT_S (panel)
        self.messages = {}                # type -> {"created", "delivered", "late", "latency"}
        # T7r2: flood counters per type (created, deliveries). T5-T6 kept one set of receivers
        # per flood: ~150,000 sets in a two-sortie run, and Python's garbage collector then
        # paused the whole mission program for seconds late in the run (dry runs).
        self.flood_count = {}             # type -> [floods created, deliveries to a node]

    # ----- setup -------------------------------------------------------------
    def add_node(self, stack):
        self.stacks[stack.name] = stack

    # ----- live parameters (SPEC 8.5) ----------------------------------------
    def set_param(self, name, value):
        """Change a radio parameter. Takes effect at the next tick and is logged then.
        The control panel (T5b) and the scripted schedule both call this."""
        if name not in LIVE_PARAMS:
            raise ValueError(f"unknown radio parameter {name!r} (allowed: {', '.join(LIVE_PARAMS)})")
        lo, hi = LIVE_PARAMS[name]
        value = float(value)
        if not lo <= value <= hi:
            raise ValueError(f"radio parameter {name} = {value} is outside [{lo}, {hi}]")
        with self.lock:
            self._pending_params.append((name, value))

    def mute(self, name, until_t):
        """T12 Review 2 item 3 (failure set): this node's radio is off until sim time until_t, then
        back (a drone silent for a while; a GCS radio outage). Test harness only."""
        with self.lock:
            self.muted[name] = float(until_t)
            if self.log:
                self.log.event(self.clock(), "radio_muted", node=name, until_t=round(float(until_t), 2))

    def kill(self, name):
        """T7r2 (D50) kill switch: this node's radio is off from the next tick on, for good."""
        with self.lock:
            self.killed.add(name)
            if self.log:
                self.log.event(self.clock(), "radio_killed", node=name)

    # ----- the tick ----------------------------------------------------------
    def advance(self, now=None):
        """Bring the radio up to sim time `now` (default: clock()). Called at tick_hz."""
        with self.lock:
            now = self.clock() if now is None else now
            if now is None or (self.now is not None and now < self.now):
                return
            self.now = now
            for name, value in self._pending_params:
                old = self.params[name]
                self.params[name] = value
                if self.log:
                    self.log.event(now, "radio_param", param=name, old=old, new=value)
            self._pending_params.clear()
            self._update_links()
            if self.log and self.log_every_s and (self._next_link_log is None or now >= self._next_link_log):
                self._log_links(now)
                self._next_link_log = now + self.log_every_s
            while self._events and self._events[0][0] <= now:
                t, _, fn = heapq.heappop(self._events)
                fn(t)

    def _update_links(self):
        pos = {}
        for name, p in self._fleet.positions_for_radio().items():   # ONLY here (rule 12)
            if p is not None and not any(math.isnan(c) for c in p):
                pos[name] = tuple(p)
        pos.update(self._fixed)
        self.positions = pos
        r = self.params["r_comm"]
        now = self.now if self.now is not None else 0.0
        muted = {n for n, u in getattr(self, "muted", {}).items() if now < u}
        names = sorted(n for n in pos if n in self.stacks and n not in self.killed and n not in muted)
        self.links = {frozenset((a, b)) for a, b in itertools.combinations(names, 2)
                      if math.dist(pos[a], pos[b]) <= r}

    def _log_links(self, now):
        """links.csv: every pair within 1.5 x R_COMM; connectivity.csv: path to the GCS."""
        r = self.params["r_comm"]
        names = sorted(n for n in self.positions if n in self.stacks)
        for a, b in itertools.combinations(names, 2):
            d = math.dist(self.positions[a], self.positions[b])
            if d <= 1.5 * r:
                self.log.row("links", gps_node=a if a != GCS else b, t_common_s=now, a=a, b=b,
                             distance_m=d, up=int(self.link_up(a, b)), r_comm_m=r)
        for n in names:
            if n != GCS:
                self.log.row("connectivity", gps_node=n, t_common_s=now, drone=n,
                             path_to_gcs=int(self.has_path(n, GCS)))

    def link_up(self, a, b):
        return frozenset((a, b)) in self.links

    def distance(self, a, b):
        pa, pb = self.positions.get(a), self.positions.get(b)
        return math.dist(pa, pb) if pa and pb else math.nan

    def neighbours_in_range(self, name):
        return sorted(n for n in self.stacks if n != name and self.link_up(name, n))

    def has_path(self, a, b):
        """Is there a chain of up links from a to b? (for connectivity logs)"""
        seen, todo = {a}, [a]
        while todo:
            n = todo.pop()
            if n == b:
                return True
            for m in self.stacks:
                if m not in seen and self.link_up(n, m):
                    seen.add(m)
                    todo.append(m)
        return False

    def schedule(self, t, fn):
        heapq.heappush(self._events, (t, next(self._order), fn))

    # ----- one hop -----------------------------------------------------------
    def transmit(self, t, frm, to, frag):
        """Put one fragment on the air from frm to to at sim time t. Decides now
        whether it survives; if so the receiver gets it at the arrival time.
        Returns the time the transmission ends (when an ACK could start coming back)."""
        p = self.params
        start = max(t, self._busy.get((frm, to), t))
        end = start + frag.nbytes * 8.0 / p["rate_bps"]
        self._busy[(frm, to)] = end
        arrive = end + p["hop_latency_s"]
        dist = self.distance(frm, to)
        if not self.link_up(frm, to):
            result = "no_link"
        elif self._dist_p(dist) > 0 and self.rng.random() < self._dist_p(dist):
            result = "distance"               # T7r2 (D47) (no random draw when p = 0)
        elif self.rng.random() < packet_error_rate(p["ber"], frag.nbytes):
            result = "ber"
        elif self.rng.random() < p["extra_loss"]:
            result = "extra"
        else:
            result = "delivered"
        typ = "ACK" if frag.kind == "ack" else frag.msg.type
        self._recent.append((start, result == "delivered"))
        while self._recent and self._recent[0][0] < start - self.RECENT_S:
            self._recent.popleft()
        st = self.stats.setdefault(typ, _Stats())
        st.sent += 1
        if result == "delivered":
            st.delivered += 1
            receiver = self.stacks[to]
            self.schedule(arrive, lambda ta: receiver.on_fragment(ta, frag, frm))
        else:
            st.lost[result] += 1
        if self.log and (typ != "HEARTBEAT" or self.cfg.get("log_heartbeat_packets", True)):
            self.log.packet(t=start, arrive=arrive, frag=frag, typ=typ, hop_from=frm, hop_to=to,
                            dist=dist, result=result)
        return end

    def _dist_p(self, d):
        p = self.params
        return distance_loss(d, p["r_comm"], p["dist_loss_start"], p["dist_loss_edge"], p["dist_loss_p_edge"])

    def recent_delivery(self):
        """Fragments put on the air in the last RECENT_S sim seconds and the share
        delivered (shown on the control panel so a BER change is visible at once)."""
        with self.lock:
            n = len(self._recent)
            ok = sum(1 for _t, d in self._recent if d)
        return {"window_s": self.RECENT_S, "fragments": n, "delivered_share": round(ok / n, 4) if n else None}

    # ----- bookkeeping used by the stacks --------------------------------------
    def message_created(self, msg):
        if msg.dst is None:                                 # floods are counted by reach
            self.flood_count.setdefault(msg.type, [0, 0])[0] += 1
            return
        m = self.messages.setdefault(msg.type, {"created": 0, "delivered": 0, "late": 0, "latency": []})
        m["created"] += 1

    def message_expired(self, msg):
        """T10: a unicast given up (give_up_s) at one hop."""
        m = self.messages.get(msg.type)
        if m is not None:
            m["expired"] = m.get("expired", 0) + 1

    def message_delivered(self, msg, t, node):
        if msg.dst is None:                                 # a flood: count who it reached
            self.flood_count.setdefault(msg.type, [0, 0])[1] += 1
            return
        m = self.messages[msg.type]
        m["delivered"] += 1
        m["latency"].append(t - msg.created)
        late = t - msg.created > msg.deadline_s
        m["late"] += int(late)
        if self.log:
            self.log.event(t, "radio_delivered", msg_id=msg.msg_id, type=msg.type, src=msg.src,
                           dst=msg.dst, latency_s=round(t - msg.created, 4), late=late)

    def summary(self):
        """Delivery numbers for summary.json."""
        with self.lock:
            frags = {}
            tot_sent = tot_del = 0
            for typ, s in sorted(self.stats.items()):
                frags[typ] = {"sent": s.sent, "delivered": s.delivered, "lost": dict(s.lost),
                              "delivery_ratio": round(s.delivered / s.sent, 4) if s.sent else None}
                tot_sent += s.sent
                tot_del += s.delivered
            msgs = {}
            for typ, m in sorted(self.messages.items()):
                lat = m["latency"]
                msgs[typ] = {"created": m["created"], "delivered": m["delivered"], "late": m["late"],
                             "expired": m.get("expired", 0),
                             "delivery_ratio": round(m["delivered"] / m["created"], 4) if m["created"] else None,
                             "latency_s": {"min": round(min(lat), 4), "mean": round(sum(lat) / len(lat), 4),
                                           "max": round(max(lat), 4)} if lat else None}
            others = len(self.stacks) - 1
            floods = {typ: {"floods": c, "mean_share_of_nodes_reached":
                            round(d / (c * others), 4) if c and others else None}
                      for typ, (c, d) in sorted(self.flood_count.items())}
            return {"fragments_per_hop": {"overall_delivery_ratio": round(tot_del / tot_sent, 4) if tot_sent else None,
                                          "by_type": frags},
                    "unicast_messages": msgs, "floods": floods, "params_at_end": dict(self.params)}


class NodeStack:
    """One node's radio software. Knows only what this node itself has heard."""

    def __init__(self, name, medium, chain_to_gcs=(), position_of=None):
        """chain_to_gcs: the planned chain of node names from the far end of the line
        to the GCS (e.g. [S1, S0, R0, GCS]); position_of(name) -> (x, y, z) or None:
        what THIS node's agent knows (own telemetry, heartbeat table)."""
        self.name = name
        self.medium = medium
        self.cfg = medium.cfg
        self.chain = list(chain_to_gcs)
        self.position_of = position_of or (lambda _n: None)
        self.on_message = None            # the agent's handler: on_message(msg, t)
        self.heard = {}                   # neighbour -> sim time last heard directly
        self._route_cache = {}            # {"t": sim time, "hop": {dst: first hop}}  (radio.route: graph)
        self._numbers = itertools.count(1)
        self._seq = itertools.count(1)
        self._pending = {}                # (msg_id, index) -> _Pending (unicast we sent)
        self._seen_unicast = set()        # (msg_id, index) already handled here
        self._reassembly = {}             # msg_id or (src, seq) -> set of indexes received
        self._flood_seen = {}             # origin -> set of (seq, index)
        medium.add_node(self)

    # ----- sending (called by the agent, from any thread) ----------------------
    def _make(self, typ, dst, payload, size, deadline_s=None):
        dl = self.cfg["deadline_s"]
        deadline = deadline_s if deadline_s is not None else dl.get(typ, dl["default"])
        # Never earlier than the radio's last tick, so events stay in time order.
        now = max(t for t in (self.medium.clock(), self.medium.now) if t is not None)
        msg = Message(typ, self.name, dst, payload, int(size), now, float(deadline),
                      msg_id=f"{self.name}:{next(self._numbers)}")
        return msg, now

    def _fragments(self, msg):
        fb, hb = self.cfg["fragment_bytes"], self.cfg["header_bytes"]
        count = max(1, math.ceil(msg.size / fb))
        sizes = [fb] * (count - 1) + [msg.size - fb * (count - 1) if msg.size else 0]
        return [Fragment(msg, i, count, s + hb) for i, s in enumerate(sizes)]

    def send(self, typ, dst, payload, size, deadline_s=None, give_up_s=None):
        """Reliable unicast to dst (SPEC 8.3). Returns the message id. give_up_s (T10): stop
        retrying (at every hop) this long after it was created; None = retry until delivered."""
        with self.medium.lock:
            msg, now = self._make(typ, dst, payload, size, deadline_s)
            msg.give_up_s = give_up_s
            self.medium.message_created(msg)
            for frag in self._fragments(msg):
                p = _Pending(frag)
                self._pending[(msg.msg_id, frag.index)] = p
                self.medium.schedule(now, lambda t, p=p: self._try_send(t, p))
            return msg.msg_id

    def flood(self, typ, payload, size):
        """Flood to every node (SPEC 8.3): each node delivers and forwards it once."""
        with self.medium.lock:
            msg, now = self._make(typ, None, payload, size)
            msg.seq = next(self._seq)
            self.medium.message_created(msg)
            for frag in self._fragments(msg):
                self._remember_flood(msg.src, msg.seq, frag.index)
                self.medium.schedule(now, lambda t, f=frag: self._broadcast(t, f))
            return msg.seq

    def send_track(self, name, payload):
        """T10 (design 5): one TRACK from the GCS to drone `name`: unicast with per-hop ACK,
        94 bytes on the air (mission/messages.py), given up after the 6 s it covers. The
        payload goes as the encoded bytes, so the follower gets exactly what the bytes carry
        (points rounded to 0.1 m)."""
        from mission.messages import TRACK_BYTES, encode_track
        gcs = self.medium._fixed.get(GCS, (0.0, 0.0, 0.0))     # the GCS antenna (a fixed node)
        drone_id = int(name.rsplit("_", 1)[-1]) % 256 if name.rsplit("_", 1)[-1].isdigit() else 0
        data = encode_track(payload, drone_id, gcs)
        span = float(payload["dt"]) * (len(payload["points"]) - 1)
        return self.send("TRACK", name, {"cmd": "TRACK", "to": name, "data": data, "gcs": tuple(gcs)},
                         max(TRACK_BYTES, len(data)), deadline_s=1.0, give_up_s=span)

    # ----- routing (uses only this node's own knowledge) -----------------------
    def neighbours(self, now):
        """Nodes heard directly within neighbour_timeout_s."""
        return {n for n, t in self.heard.items() if now - t <= self.cfg["neighbour_timeout_s"]}

    def next_hop(self, dst, now, avoid=None):
        """SPEC 8.3: the chain neighbour toward the GCS if it is a current neighbour;
        otherwise the neighbour closest to dst, if it is closer than we are (greedy)."""
        nb = self.neighbours(now)
        if dst in nb:
            return dst
        if dst == GCS and self.name in self.chain:
            i = self.chain.index(self.name)
            if i + 1 < len(self.chain) and self.chain[i + 1] in nb:
                return self.chain[i + 1]
        if self.cfg.get("route", "greedy") == "graph":
            hop = self._graph_hop(dst, nb, now)
            if hop is not None and hop != avoid:
                return hop                    # (no path in what this node knows: greedy, as before)
            # T12-65 (inf_head_s2, 1,772-1,800 s): two lane drones each had the other as the first hop
            # of its path (each counted on a link from the other to a relay that neither heard) and a
            # marker report went back and forth between them for 28 s. A fragment is never handed
            # straight back to the node it came from: greedy instead, which only ever moves nearer.
        target, me = self.position_of(dst), self.position_of(self.name)
        if target is None or me is None:
            return None
        best, best_d = None, math.dist(me, target)
        for n in sorted(nb):
            p = self.position_of(n)
            if n != avoid and p is not None and math.dist(p, target) < best_d:
                best, best_d = n, math.dist(p, target)
        return best

    def _graph_hop(self, dst, nb, now):
        """T12-59 (radio.route: graph): the first hop of the cheapest PATH to dst through the nodes whose
        positions this node knows (its own heartbeat table: heartbeats are flooded, so it knows all of
        them). Greedy forwarding hands a message to the neighbour nearest the destination even when
        nobody is further on from there: in inf_cam4 (830 s) a spare flying out below the relay fan
        took every TRACK for the eleven lanes and could pass none on for 10 s. A hop costs its expected
        number of sendings, 1 / (1 - distance loss), so hops inside the loss-free range are preferred
        to the longest one that still reaches. The first hop must be a neighbour heard directly."""
        tab = self._route_cache
        if not tab or now - tab["t"] >= float(self.cfg.get("route_cache_s", 0.2)) or now < tab["t"] or \
                tab["hop"].get(dst) not in nb:
            tab = self._route_cache = {"t": now, "hop": self._graph_table(nb)}
        return tab["hop"].get(dst)

    def _graph_table(self, nb):
        """dst -> first hop, for every node this one knows a path to (one shortest-path pass)."""
        import numpy as np
        prm = self.medium.params
        names, pts = [], []
        for n in self.medium.stacks:              # (the names: the manifest; the positions: what we heard)
            q = self.position_of(n)
            if q is not None:
                names.append(n)
                pts.append(q)
        if self.name not in names:
            return {}
        P = np.asarray(pts, float)
        d = np.linalg.norm(P[:, None, :] - P[None, :, :], axis=2) + float(self.cfg.get("route_slack_m", 3.0))
        r = prm["r_comm"]                         # (positions are a heartbeat old: every hop counts a little longer)
        r0, r1, pe = prm["dist_loss_start"] * r, max(prm["dist_loss_edge"], prm["dist_loss_start"]) * r, prm["dist_loss_p_edge"]
        loss = np.where(d <= r0, 0.0, np.where(d <= r1, pe * (d - r0) / max(r1 - r0, 1e-9),
                                              pe + (1.0 - pe) * (d - r1) / max(r - r1, 1e-9)))
        cost = np.where(loss > 0.7, np.inf, 1.0 / np.maximum(1.0 - loss, 1e-9))
        me = names.index(self.name)
        cost[me, [k for k, n in enumerate(names) if n not in nb]] = np.inf     # the first hop: a neighbour heard directly
        N = len(names)
        dist = np.full(N, np.inf)
        first = [None] * N
        dist[me] = 0.0
        done = np.zeros(N, bool)
        for _ in range(N):
            a = int(np.argmin(np.where(done, np.inf, dist)))
            if done[a] or not np.isfinite(dist[a]):
                break
            done[a] = True
            better = np.nonzero(~done & (dist[a] + cost[a] < dist))[0]
            for k in better:
                dist[k] = dist[a] + cost[a, k]
                first[k] = names[k] if a == me else first[a]
        return {names[k]: first[k] for k in range(N) if first[k] is not None}

    # ----- inner workings (run inside Medium.advance, lock held) ---------------
    def _try_send(self, t, p):
        key = (p.frag.msg.msg_id, p.frag.index)
        if key not in self._pending:          # ACKed meanwhile
            return
        msg = p.frag.msg
        if msg.give_up_s is not None and t - msg.created > msg.give_up_s:
            # T10: a TRACK is worth nothing after its 6 s (a newer one carries the same committed
            # points further); retrying it for ever only loads the links
            del self._pending[key]
            self.medium.message_expired(msg)
            return
        hop = self.next_hop(p.frag.msg.dst, t, avoid=p.frm)
        timeout = self.cfg["ack_timeout_s"]
        if hop is None:                       # nobody to give it to yet: try again later
            self.medium.schedule(t + timeout, lambda tt: self._try_send(tt, p))
            return
        p.attempts += 1
        p.next_hop = hop
        frag = Fragment(p.frag.msg, p.frag.index, p.frag.count, p.frag.nbytes, "data", p.attempts)
        end = self.medium.transmit(t, self.name, hop, frag)
        self.medium.schedule(end + timeout, lambda tt: self._try_send(tt, p))

    def _broadcast(self, t, frag):
        for n in self.medium.neighbours_in_range(self.name):
            self.medium.transmit(t, self.name, n, frag)

    def _remember_flood(self, origin, seq, index):
        seen = self._flood_seen.setdefault(origin, set())
        if (seq, index) in seen:
            return False
        seen.add((seq, index))
        mem = self.cfg["flood_memory"]
        if len(seen) > mem + mem // 4:                  # forget the oldest, in batches
            # T7r2: pruning on EVERY new fragment once the memory was full sorted 2000 entries
            # per heartbeat heard; after about 400 s of flight (2000 heartbeats per origin)
            # the radio slowed down, heartbeats arrived late, and the late drones were taken as
            # standing still (false safety holds, dry runs at sim ~540 s). Now a quarter of
            # the memory is dropped at once, so the sort runs once per 500 heartbeats.
            oldest = sorted(seen)[: len(seen) - mem]
            seen.difference_update(oldest)
        return True

    def on_fragment(self, t, frag, frm):
        """A fragment arrived from neighbour frm (called by the Medium)."""
        self.heard[frm] = t
        msg = frag.msg
        if frag.kind == "ack":
            self._pending.pop((msg.msg_id, frag.index), None)
            return
        if msg.dst is None:                               # ---- a flood
            if msg.src == self.name or not self._remember_flood(msg.src, msg.seq, frag.index):
                return                                    # ours, or seen before: drop
            self._broadcast(t, frag)                      # forward once
            self._collect(t, (msg.src, msg.seq), frag)
            return
        # ---- unicast: always ACK (our ACK may have been lost last time) ---------
        ack = Fragment(msg, frag.index, frag.count, self.cfg["ack_bytes"], "ack")
        self.medium.transmit(t, self.name, frm, ack)
        key = (msg.msg_id, frag.index)
        if key in self._seen_unicast:
            return                                        # a repeat: already handled
        self._seen_unicast.add(key)
        if msg.dst == self.name:
            self._collect(t, msg.msg_id, frag)
        else:                                             # pass it on toward dst
            if frag.index == 0 and self.name not in msg.route:
                msg.route.append(self.name)               # T11 item 6: relay order (first fragment's path)
            p = _Pending(frag, frm=frm)
            self._pending[key] = p
            self._try_send(t, p)

    def _collect(self, t, key, frag):
        got = self._reassembly.setdefault(key, set())
        got.add(frag.index)
        if len(got) == frag.count:
            del self._reassembly[key]
            self.medium.message_delivered(frag.msg, t, self.name)
            if self.on_message:
                self.on_message(frag.msg, t)
