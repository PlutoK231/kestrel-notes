"""
clock.py - the conductor's plan clock (T12-44, T12 Review 6: separation must hold at any speed).

The plan is safe only if everyone is at the same moment of it. When the GCS is late (a slow or busy
machine, a tick that takes seconds) or its radio is out, the TRACKs (6 s each) run out in the air.
Before, each drone then stopped by itself while the plan's clock ran on: everyone was late by a
different amount. Now:
  * the DRONES play the last SLOW_TAIL_S of a TRACK that is not renewed ever slower, so that they come
    to rest together at its end (agents/follower.py, Follower.play_time): all hold the TRACK of the
    same tick, so they stay spaced as planned;
  * the CONDUCTOR's plan clock stands still with them: plan time = sim time - shift. After a gap it
    goes on from exactly where the drones are (played()), and picks up speed over RAMP_S.
  * battery time does not stand still: the drones in the air have used the gap (takeoff moved back).
With no gap, plan time = sim time and every TRACK is passed on unchanged.
"""
import math

import numpy as np

TRACK_S = 6.0         # what a TRACK covers (conductor.snip_s)
SLOW_TAIL_S = 2.0     # the drones slow down over the last 2 s of a TRACK (played over 4 s)
RAMP_S = 6.0          # back from rest to full speed over this long
DEAF_S = 3.0          # most of the fleet unheard this long = the GCS's own radio is out


def played(g, track_s=TRACK_S):
    """How much of a TRACK (track_s long) a drone has played g seconds after its first point (no newer one)."""
    lim = track_s - SLOW_TAIL_S
    if g <= lim:
        return g, 1.0
    u = g - lim
    if u >= 2.0 * SLOW_TAIL_S:
        return track_s, 0.0
    return lim + u - u * u / (4.0 * SLOW_TAIL_S), 1.0 - u / (2.0 * SLOW_TAIL_S)


class PlanClock:
    """Wraps a Conductor: tick(now, heartbeats) in sim time, TRACKs back in sim time."""

    def __init__(self, conductor, log=None):
        self.c, self.log = conductor, log or (lambda t, s: None)
        # T12-57: the drones hold snip_s + track_ahead_s of their plan, and slow down only at its end
        self.track_s = float(getattr(conductor, "track_s", TRACK_S))
        self.shift, self.ramp = 0.0, None      # settled shift; ramp = (t0, tau0, rate0, T)
        self.last = None                       # sim time of the last tick streamed
        self.sent_at = {}                      # name -> {seq: sim time of that TRACK's first point}
        self.deaf_since = None
        self.gaps = 0

    def tau(self, t):
        if self.ramp is None:
            return t - self.shift
        t0, tau0, r0, T = self.ramp
        s = t - t0
        if s <= 0:
            return tau0 + r0 * s
        if s <= T:
            return tau0 + r0 * s + (1.0 - r0) * s * s / (2.0 * T)
        return tau0 + r0 * T + (1.0 - r0) * T / 2.0 + (s - T)

    def _airborne(self):
        from mission.conductor.core import AIRBORNE
        return [n for n in self.c.names if self.c.state[n] in AIRBORNE]

    def _resume(self, now, t_ref):
        """The drones' last TRACK began at t_ref: if they have begun to slow down, move the clock."""
        p, r0 = played(now - t_ref, self.track_s)
        if r0 >= 1.0:
            return
        tau_now = self.tau(t_ref + p)
        d0 = now - tau_now
        old = now - self.tau(now)
        T = RAMP_S * (1.0 - r0)
        final = math.ceil((d0 + (1.0 - r0) * T / 2.0) * 2.0 - 1e-9) / 2.0    # (on the plan's 0.5 s grid)
        T = 2.0 * (final - d0) / (1.0 - r0)
        self.ramp, self.shift = (now, tau_now, r0, T), final
        for n in self._airborne():
            self.c.takeoff[n] -= final - old
        self.gaps += 1
        self.log(now, f"!! PLAN CLOCK: the drones' last TRACK was {now - t_ref:.1f} s old; the plan stands "
                      f"{final - old:.1f} s and goes on from where they are")

    def tick(self, now, hb):
        hb = hb or {}
        air = self._airborne()
        if self.last is not None and len(air) >= 2:
            # (a drone that has landed or was lost long ago is not counted: states of the conductor)
            heard = [n for n in air if n in hb and now - float(hb[n].get("t", -1e9)) <= DEAF_S]
            if len(heard) < 0.5 * len(air):
                if self.deaf_since is None:
                    self.deaf_since = now
                    self.log(now, "!! most of the fleet is silent: the GCS's own radio is out; the plan stands still")
                return {}                           # (nothing is granted to drones that do not hear us)
            t_ref = self.last
            if self.deaf_since is not None:
                seqs = [self.sent_at[n].get(hb[n].get("track_seq")) for n in heard if n in self.sent_at]
                seqs = sorted(x for x in seqs if x is not None)
                t_ref = min(t_ref, seqs[len(seqs) // 2]) if seqs else t_ref
                self.deaf_since = None
            self._resume(now, t_ref)
        self.last = now
        off = now - self.tau(now)
        if self.ramp is not None and now - self.ramp[0] > self.ramp[3] + 7.0:
            self.ramp = None                        # (settled: the shift is on the grid)
        if off > 0:
            hb = {n: dict(h, t=float(h.get("t", now)) - off) for n, h in hb.items()}
        tp = self.tau(now)
        if off > 0:                                 # (onto the plan's own grid, never ahead of where the drones are)
            g0 = float(self.c.ts[0]) if hasattr(self.c, "ts") else 0.0
            tp = g0 + math.floor((tp - g0) * 2.0 + 1e-6) / 2.0
        out = self.c.tick(tp, hb)
        res = {}
        for n, m in (out or {}).items():
            if off > 0 or self.ramp is not None:
                m = self._warp(now, m)
            res[n] = m
            s = self.sent_at.setdefault(n, {})
            s[m["seq"]] = now
            for k in [k for k in s if k < m["seq"] - 60]:
                del s[k]
        return res

    def _warp(self, now, m):
        P, dt = np.asarray(m["points"], float), float(m["dt"])
        x = np.clip([(self.tau(now + k * dt) - float(m["t_start"])) / dt for k in range(len(P))], 0.0, len(P) - 1.0)
        lo = np.floor(x).astype(int)
        hi = np.minimum(lo + 1, len(P) - 1)
        w = (x - lo)[:, None]
        land = m.get("land_k")
        if land is not None:
            ks = np.nonzero(x >= land - 1e-9)[0]
            land = int(ks[0]) if len(ks) else None
        return dict(m, t_start=float(now), points=P[lo] * (1 - w) + P[hi] * w, land_k=land)

    def all_down(self, now):
        return self.c.all_down(self.tau(now))

    def end(self, now):
        if self.c.t_end > self.tau(now):
            self.c.t_end = self.tau(now)
