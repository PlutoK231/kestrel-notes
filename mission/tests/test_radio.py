"""
T5 radio tests (SPEC section 8): no simulator needed.
Run:  python3 -m pytest mission/tests

The drones are replaced by a FakeFleet whose positions the test sets by hand.
"""

import ast
import os

import pytest

from mission.radio import GCS, Fragment, Medium, Message, NodeStack, packet_error_rate
from mission.settings import REPO_ROOT, load_config

CFG = load_config()
RADIO = CFG["radio"]
R = 100.0                                         # test range


class FakeFleet:
    def __init__(self, positions):
        self.pos = dict(positions)

    def positions_for_radio(self):
        return dict(self.pos)


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def network(positions, chain=(), seed=1, gcs=None, known=None):
    """A medium plus one stack per node. known: positions the nodes 'know' (heartbeats)."""
    clock = Clock()
    fixed = {GCS: gcs} if gcs else {}
    medium = Medium(FakeFleet(positions), fixed, RADIO, R, clock, seed=seed)
    knowledge = dict(known or {}, **positions, **fixed)
    stacks = {n: NodeStack(n, medium, chain, position_of=knowledge.get) for n in list(positions) + list(fixed)}
    inbox = {n: [] for n in stacks}
    for n, s in stacks.items():
        s.on_message = lambda msg, t, n=n: inbox[n].append((msg, t))
    return medium, stacks, inbox, clock


def run(medium, clock, until, dt=0.05):
    while clock.t < until:
        clock.t = round(clock.t + dt, 6)
        medium.advance()


def one_hop_loss(medium, n=10000, nbytes=1064):
    """Send n single fragments A -> B straight through the medium, count losses."""
    msg = Message("TEST", "A", "B", None, nbytes - 40, 0.0, 10.0, "A:1")
    lost = 0
    for _ in range(n):
        before = medium.stats.get("TEST")
        d0 = before.delivered if before else 0
        medium.transmit(0.0, "A", "B", Fragment(msg, 0, 1, nbytes))
        lost += int(medium.stats["TEST"].delivered == d0)
    return lost / n


def test_per_formula():
    assert packet_error_rate(0.0, 1064) == 0.0
    assert packet_error_rate(1.0, 10) == 1.0
    # SPEC 8.2 / task T5: full 1064 B fragment at 1e-5 -> about 8 %, at 1e-4 -> about 57 %.
    assert packet_error_rate(1e-5, 1064) == pytest.approx(1 - (1 - 1e-5) ** 8512)
    assert packet_error_rate(1e-5, 1064) == pytest.approx(0.082, abs=0.001)
    assert packet_error_rate(1e-4, 1064) == pytest.approx(0.573, abs=0.001)


def test_link_at_exactly_r_comm_is_up_just_beyond_is_down():
    medium, *_ = network({"A": (0, 0, 20), "B": (R, 0, 20), "C": (0, R + 0.01, 20)})
    medium.advance(0.0)
    assert medium.link_up("A", "B")
    assert not medium.link_up("A", "C")


def test_ber_zero_delivers_everything():
    medium, *_ = network({"A": (0, 0, 20), "B": (50, 0, 20)})
    medium.advance(0.0)
    assert one_hop_loss(medium, 2000) == 0.0


def test_extra_loss_03_loses_about_30_percent():
    medium, *_ = network({"A": (0, 0, 20), "B": (50, 0, 20)})
    medium.set_param("extra_loss", 0.3)
    medium.advance(0.0)
    assert one_hop_loss(medium) == pytest.approx(0.30, abs=0.03)


def test_ber_giving_per_half_loses_about_half():
    ber = 1 - 0.5 ** (1 / (8 * 1064))             # PER exactly 0.5 for a 1064 B fragment
    assert packet_error_rate(ber, 1064) == pytest.approx(0.5)
    medium, *_ = network({"A": (0, 0, 20), "B": (50, 0, 20)})
    medium.set_param("ber", ber)
    medium.advance(0.0)
    assert one_hop_loss(medium, 10000) == pytest.approx(0.5, abs=0.03)


def test_reliable_message_gets_through_at_per_half():
    ber = 1 - 0.5 ** (1 / (8 * 1064))
    pos = {"A": (0, 0, 20), "B": (60, 0, 20)}
    medium, stacks, inbox, clock = network(pos, chain=["A", "B"])
    medium.set_param("ber", ber)
    stacks["A"].heard["B"] = 0.0                 # A has heard B (as if from a heartbeat)
    stacks["A"].send("POI_REPORT", "B", "hello", 15000)
    run(medium, clock, 20.0)
    assert [m.payload for m, _ in inbox["B"]] == ["hello"]
    st = medium.stats["POI_REPORT"]
    assert st.sent > 15 and st.lost["ber"] > 0    # it needed retransmissions


def test_report_crosses_three_hops_to_gcs_at_ber_zero_quickly():
    pos = {"S1": (150, 0, 20), "S0": (90, 0, 20), "R0": (40, 0, 20)}
    medium, stacks, inbox, clock = network(pos, chain=["S1", "S0", "R0", GCS], gcs=(-20, 0, 2))
    for s in stacks.values():                    # everyone floods a hello so neighbours are known
        s.flood("HEARTBEAT", None, 80)
    run(medium, clock, 0.2)
    stacks["S1"].send("POI_REPORT", GCS, "rep", 15000)
    t0 = clock.t
    run(medium, clock, t0 + 2.0)
    (msg, t), = inbox[GCS][-1:]
    assert msg.payload == "rep"
    # 15 fragments x 1064 B at 2 Mbit/s = 64 ms per hop, pipelined, plus latency: well under 1 s.
    assert t - msg.created < 0.5


def test_greedy_fallback_when_chain_neighbour_out_of_range():
    # Chain says S1 -> S0 -> GCS, but S0 is far away; R0 is in range and closer to the GCS.
    pos = {"S1": (100, 0, 20), "S0": (100, 500, 20), "R0": (40, 0, 20)}
    medium, stacks, inbox, clock = network(pos, chain=["S1", "S0", GCS], gcs=(0, 0, 2))
    for s in stacks.values():
        s.flood("HEARTBEAT", None, 80)
    run(medium, clock, 0.2)
    assert "S0" not in stacks["S1"].neighbours(clock.t)
    assert stacks["S1"].next_hop(GCS, clock.t) == "R0"
    stacks["S1"].send("POI_REPORT", GCS, "x", 100)
    run(medium, clock, 1.0)
    assert [m.payload for m, _ in inbox[GCS] if m.type == "POI_REPORT"] == ["x"]


def test_chain_neighbour_preferred_when_in_range():
    pos = {"S1": (100, 0, 20), "S0": (60, 30, 20), "R0": (40, 0, 20)}
    medium, stacks, _inbox, clock = network(pos, chain=["S1", "S0", "R0", GCS], gcs=(-100, 0, 2))
    for s in stacks.values():
        s.flood("HEARTBEAT", None, 80)
    run(medium, clock, 0.2)
    assert stacks["S1"].next_hop(GCS, clock.t) == "S0"   # R0 is closer to the GCS, chain wins


def test_each_node_forwards_a_flood_once():
    # A line of 5 nodes 60 m apart: a flood from one end must reach the other,
    # and each node puts it on the air exactly once.
    pos = {f"N{i}": (60.0 * i, 0, 20) for i in range(5)}
    medium, stacks, inbox, clock = network(pos)
    rows = []

    class Log:
        def packet(self, **kw):
            rows.append(kw)

        def event(self, *a, **kw):
            pass
    medium.log = Log()
    stacks["N0"].flood("COMMAND", "START", 60)
    run(medium, clock, 1.0)
    for n in ("N1", "N2", "N3", "N4"):
        assert [m.payload for m, _ in inbox[n]] == ["START"]
    assert inbox["N0"] == []                       # the origin doesn't deliver to itself
    senders = [r["hop_from"] for r in rows]
    # every node broadcasts once, to each of its in-range neighbours (1 or 2 here)
    assert sorted(set(senders)) == ["N0", "N1", "N2", "N3", "N4"]
    for n in pos:
        assert senders.count(n) == len(medium.neighbours_in_range(n))


def test_set_param_takes_effect_at_next_tick_and_is_logged():
    events = []

    class Log:
        def packet(self, **kw):
            pass

        def event(self, t, kind, **kw):
            events.append((t, kind, kw))
    medium, *_ = network({"A": (0, 0, 20), "B": (80, 0, 20)})
    medium.log = Log()
    medium.advance(1.0)
    medium.set_param("r_comm", 50)
    assert medium.params["r_comm"] == R and medium.link_up("A", "B")   # not yet
    medium.advance(1.05)
    assert medium.params["r_comm"] == 50 and not medium.link_up("A", "B")
    assert events == [(1.05, "radio_param", {"param": "r_comm", "old": R, "new": 50.0})]
    with pytest.raises(ValueError):
        medium.set_param("ber", 2.0)
    with pytest.raises(ValueError):
        medium.set_param("colour", 1)


def test_only_radio_py_calls_positions_for_radio():
    """CLAUDE.md rule 12: only radio.py may see every drone's position."""
    offenders = []
    mission = os.path.join(REPO_ROOT, "mission")
    for folder, _dirs, files in os.walk(mission):
        for f in files:
            path = os.path.join(folder, f)
            if not f.endswith(".py") or "tests" in os.path.relpath(path, mission).split(os.sep):
                continue
            tree = ast.parse(open(path).read())     # real calls only, not comments or docstrings
            calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
                     and getattr(n.func, "attr", getattr(n.func, "id", None)) == "positions_for_radio"]
            if calls and os.path.relpath(path, mission) != "radio.py":
                offenders.append(os.path.relpath(path, REPO_ROOT))
    assert offenders == [], f"only mission/radio.py may call positions_for_radio(): {offenders}"


# ---- T12-59: the recorded dead end of greedy forwarding (inf_cam4, sim 830 s) ------------------------
INF_CAM4_830 = {   # airborne drones as flown; the relay fan bends north to the line at y = 249
    "R0": (-575.0, 12.5, 50.0), "R1": (-550.5, 57.2, 50.0), "R2": (-525.1, 102.0, 50.0),
    "R3": (-499.6, 146.8, 50.0), "R4": (-474.1, 191.5, 50.0), "R5": (-449.6, 236.7, 50.0),
    "home3": (-564.2, -12.9, 26.0), "home4": (-599.2, 76.9, 26.0), "home5": (-620.5, 50.6, 26.0),
    "spare4": (-508.7, -15.2, 74.0), "spare6": (-500.3, 15.9, 74.0),      # flying out below the fan
    **{f"S{k}": (-424.6 + 84.93 * k, 248.8, 50.0) for k in range(11)}}


def _track_to_lane8(route):
    clock = Clock()
    gcs = (-615.0, 0.0, 2.0)
    medium = Medium(FakeFleet(INF_CAM4_830), {GCS: gcs}, dict(RADIO, route=route), R, clock, seed=3)
    know = dict(INF_CAM4_830, **{GCS: gcs})
    stacks = {n: NodeStack(n, medium, (), position_of=know.get) for n in know}
    got = []
    stacks["S8"].on_message = lambda msg, t: got.append((msg.type, t))
    for n, s in stacks.items():
        if n != "S8":
            s.on_message = lambda msg, t: None
        s.flood("HEARTBEAT", None, 80)
    run(medium, clock, 0.3)
    for k in range(5):                                         # five TRACK-sized unicasts, 1 s apart
        stacks[GCS].send("TRACK", "S8", {"k": k}, 166, deadline_s=1.0, give_up_s=6.0)
        run(medium, clock, clock.t + 1.0)
        for st in stacks.values():                             # (heartbeats go on: neighbours stay known)
            st.flood("HEARTBEAT", None, 80)
    run(medium, clock, clock.t + 0.3)
    return [t for typ, t in got if typ == "TRACK"], stacks, clock.t


def test_greedy_forwarding_dead_ends_at_a_spare_below_the_relay_fan_and_graph_routing_does_not():
    """T12-59. Seen in inf_cam4 at 830 s: the spare flying out at 74 m near y = 16 was the neighbour
    nearest the destination for three relays, and had nobody further on: every TRACK for the lanes stopped
    for about 10 s, the far surveyors slowed down alone and four were lost. With radio.route: graph each
    node sends along a path through the drones whose positions it has heard."""
    arrived, stacks, now = _track_to_lane8("greedy")
    assert arrived == []                                        # as flown: nothing gets through
    assert stacks["R1"].next_hop("S8", now) == "spare6" and stacks["spare6"].next_hop("S8", now) is None
    arrived, stacks, now = _track_to_lane8("graph")
    assert len(arrived) == 5                                    # every one arrives
    assert stacks["R1"].next_hop("S8", now) == "R2"             # along the fan, inside the loss-free range
    assert stacks["spare6"].next_hop("S8", now) == "R2"         # and a spare that is handed one passes it back to the fan
    # a destination nobody has heard of: no path, and the greedy rule's answer (None here) is kept
    assert stacks["R1"].next_hop("nobody", now) is None


def test_a_fragment_is_never_handed_straight_back_to_the_node_it_came_from():
    """T12-65. Seen in inf_head_s2 at 1,772-1,800 s (real simulator): two lane drones had not heard the
    relay next to them for a while. Each one's cheapest path started with the other (it counted on a
    link from the other to the relay), so a marker report went back and forth between the two for 28 s
    and reached the GCS 29 s after the detection (the limit is 10 s)."""
    clock = Clock()
    gcs = (-615.0, 0.0, 2.0)
    pos = {"R": (-535.0, 0.0, 50.0), "A": (-447.0, 12.0, 50.0), "B": (-447.0, -12.0, 50.0)}
    medium = Medium(FakeFleet(pos), {GCS: gcs}, dict(RADIO, route="graph"), R, clock, seed=1)
    know = dict(pos, **{GCS: gcs})
    stacks = {n: NodeStack(n, medium, (), position_of=know.get) for n in know}
    for s in stacks.values():
        s.on_message = lambda msg, t: None
        s.flood("HEARTBEAT", None, 80)
    run(medium, clock, 0.3)
    for n in ("A", "B"):                                       # neither has heard the relay lately
        stacks[n].heard.pop("R", None)
    now = clock.t
    assert stacks["A"].next_hop(GCS, now) == "B" and stacks["B"].next_hop(GCS, now) == "A"   # the flown loop
    assert stacks["B"].next_hop(GCS, now, avoid="A") != "A"    # B got it from A: never straight back
    assert stacks["A"].next_hop(GCS, now, avoid="B") != "B"
    # end to end: a report from A must not bounce; it waits and goes through once the relay is heard again
    hops = []
    send = medium.transmit
    medium.transmit = lambda t, a, b, frag: (hops.append((a, b, frag.kind)), send(t, a, b, frag))[1]
    got = []
    stacks[GCS].on_message = lambda msg, t: got.append(msg.type)
    stacks["A"].send("POI_REPORT", GCS, {"id": 3}, 400)
    run(medium, clock, clock.t + 2.0)
    assert ("B", "A", "data") not in hops                      # B never hands it back
    for s in stacks.values():
        s.flood("HEARTBEAT", None, 80)                         # the relay is heard again
    run(medium, clock, clock.t + 3.0)
    assert got.count("POI_REPORT") == 1                        # and it does arrive
