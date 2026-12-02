"""
Decision 95 (T7r2 camera mission B, 23 Nov): a bad clock-offset measurement put the drones'
common clocks up to 1.9 s apart, and two relays then counted two LIVE relays as silent (their
heartbeat stamps looked 1.9 s old) for the whole sortie: the chain was spaced for 2 relays,
a hop stretched to 108.6 m and a relay and the west surveyor came 19.83 m apart.

  1. Fleet.clock_differences never assumes 1.0 sim s per wall s: when the first drone's clock
     does not move during the sampling, the arrival-time differences are no longer turned
     into fake offsets.
  2. Silence is measured on the listener's OWN clock (arrival times), so a skew between the
     drones' clocks cannot make a live drone look silent (relays and GCS).
"""

from mission.fleet import Fleet
from mission.agents.base import Entry
from mission.tests.test_t7r2_agents import RELAYS, SURV, all_heard, gcs_stub, relay


class StubDrone:
    """clock_sample() plays back (boot clock, wall arrival) pairs; the last one repeats."""

    def __init__(self, pairs):
        self.pairs, self.i = pairs, 0

    def clock_sample(self):
        p = self.pairs[min(self.i, len(self.pairs) - 1)]
        self.i += 1
        return p


def stub_fleet(drones):
    f = Fleet.__new__(Fleet)
    f._drones = drones
    f.vehicles = [type('V', (), {'name': n})() for n in drones]
    return f


def test_offsets_are_not_invented_when_the_sim_clock_does_not_move_while_sampling():
    """Camera mission B: all clocks equal (lock-step), the sim at 0.05x, so during the 2 s of
    sampling no new message arrived; the last messages had arrived up to 1 s apart in wall
    time. Old code: rate fell back to 1.0 and the offsets came out +-1 s."""
    walls = {"A": 100.0, "B": 99.0, "C": 100.9}                    # wall arrival of the newest message
    f = stub_fleet({n: StubDrone([(500.0, w)]) for n, w in walls.items()})
    offsets, rate = f.clock_differences(samples=5, gap_wall_s=0.0)
    assert rate == 0.0
    assert all(abs(v) < 1e-9 for v in offsets.values()), offsets


def test_rate_and_real_offsets_are_measured_when_the_clocks_move():
    """Sim at 0.05x; B's clock really is 0.3 s ahead, C's 0.2 s behind; messages arrive at
    different wall moments. The measured offsets are the real ones (to 0.01 s)."""
    rate = 0.05
    real = {"A": 0.0, "B": 0.3, "C": -0.2}
    lag = {"A": 0.0, "B": 0.7, "C": 1.3}                          # wall delay of each drone's stream

    def pairs(n):
        out = []
        for i in range(12):
            w = 10.0 + 2.0 * i + lag[n]                           # one message per 2 s of wall time
            b = 100.0 + real[n] + rate * (w - 10.0)
            out.append((b, w))
        return out
    f = stub_fleet({n: StubDrone(pairs(n)) for n in real})
    offsets, r = f.clock_differences(samples=12, gap_wall_s=0.0)
    assert abs(r - rate) < 1e-9
    for n in real:
        assert abs(offsets[n] - real[n]) < 0.01, (n, offsets[n])


def skewed(table, name, state, recv_t, skew, slot, role="relay"):
    """Heard at recv_t on OUR clock; its own clock stamps the heartbeat `skew` s earlier."""
    table._rows[name] = Entry(0.0, 0.0, 20.0, 0, 0, 0, recv_t - skew, recv_t, role, slot, state, 1,
                              {"pad": None, "sortie": 1})


def test_a_relay_whose_clock_lags_still_counts_while_its_heartbeats_arrive():
    r = relay(0)                                                   # relay 12 in camera mission B
    skewed(r.table, RELAYS[1], "on_station", 999.9, 1.9, 1)        # clock 1.9 s behind, heard now
    skewed(r.table, RELAYS[2], "on_station", 999.95, 0.0, 2)
    skewed(r.table, RELAYS[3], "on_station", 999.9, 1.6, 3)
    assert r.counted_relays(1000.0) == [0, 1, 2, 3]
    skewed(r.table, RELAYS[1], "on_station", 998.8, 1.9, 1)        # really silent 1.1 s: suspected
    assert r.counted_relays(1000.0) == [0, 2, 3]


def test_gcs_does_not_take_a_lagging_clock_for_silence():
    g = gcs_stub()
    all_heard(g, 1000.0)
    skewed(g.table, RELAYS[1], "on_station", 1000.0, 3.5, 1)       # stamps 3.5 s old, arriving now
    g.watch_losses(1000.0)
    g.watch_losses(1001.0)
    assert not g.lost
    all_heard(g, 1001.0)
    skewed(g.table, RELAYS[1], "on_station", 997.5, 0.0, 1)        # really silent 3.5 s
    g.watch_losses(1001.0)
    assert list(g.lost) == [RELAYS[1]]
