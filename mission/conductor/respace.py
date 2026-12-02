"""
respace.py - closing the gap a lost surveyor leaves, at once (T12 Review 2 item 4; the owner's
85 m rule: "losing any ONE drone is closed by re-spacing within 0.95 x R_COMM with no spare").

Lesson from T8: 15.4 s without radio behind a lost surveyor. So the conductor does not wait for
the loss to be confirmed:

  * a WORKING surveyor silent for respace_s (3 s; not when most of the fleet is silent, that is
    the GCS's own radio) is SUSPECTED: the lanes that are left spread evenly over the same span
    (11 lanes 85 m apart -> 10 lanes 94.4 m apart, inside 0.95 x R_COMM), each sliding sideways at
    respace_mps. Their committed tracks change only from what was not yet streamed (the commit
    rule), and the whole change is checked like any grant: separation, fence, radio.
  * if the drone speaks again before it is declared lost, the lanes slide back;
  * if it is lost, ONE spare is sent (core.losses, jobs.plan_vacant). It arrives STRAIGHT ABOVE
    the empty place (it bridges the radio from there), the lanes slide back to their own places,
    and it comes down into the gap (the lane's "side 0" way in).
  * with more lanes lost than the span allows at 0.95 x R_COMM, the lanes keep that spacing from
    the west and the east edge of the forest is left unswept until a spare is in (reported).

Every lane's x is a function of time from here on: geometry.lane_xt[lane] (n,). A spare on its
way to a lane that moved is moved with it from where it is near that lane.
"""
import numpy as np


class Respace:
    """Mixed into the Conductor."""

    def lanes_absent(self, t):
        """Lanes to leave out of the spacing now: suspected, or vacant and not yet being refilled."""
        out = set(self.suspect)
        for pos in self.vacant:
            if pos[0] == "surveyor" and t < self.restore_at.get(pos, np.inf):
                out.add(pos)
        # A lane whose own spare is already beside it is NOT closed by its neighbours (they would
        # slide into that spare): the spare takes the place over as soon as the loss is confirmed.
        i = self.i(t + self.snip)
        for j in self.jobs:
            if j["pos"] in out and j["state"] in ("out", "above") and j.get("spare"):
                p = self.R[j["spare"]][i]
                if abs(p[0] - self.geo.lane_xt[j["pos"][1]][i]) <= 1.5 * self.geo.half_lane:
                    out.discard(j["pos"])
        return out

    def lane_targets(self, absent):
        """{lane: x} for the lanes that are there: evenly over the original span, never more than
        hop_margin x R_COMM apart (then from the west, the east end left open)."""
        lanes = sorted(self.lane_x0)
        here = [k for k in lanes if ("surveyor", k) not in absent]
        if len(here) == len(lanes) or len(here) < 2:
            return {k: self.lane_x0[k] for k in here}
        x_a, x_b = self.lane_x0[lanes[0]], self.lane_x0[lanes[-1]]
        step = min((x_b - x_a) / (len(here) - 1), self.chk.hop_m)
        return {k: x_a + j * step for j, k in enumerate(here)}

    def suspicion(self, t, hb, gcs_deaf):
        """Called from hear(): who is suspected now."""
        c = self.c
        if not c.get("respace", False):
            return
        lim = float(c.get("respace_s", 3.0))
        for pos, n in list(self.holder.items()):
            if pos[0] != "surveyor":
                continue
            quiet = t - self.last_hb.get(n, t)
            if quiet > lim and not gcs_deaf and self.state[n] == "work":
                if pos not in self.suspect:
                    self.suspect.add(pos)
                    self.log(t, f"!! SUSPECT {n[-2:]} at S{pos[1]}: silent for {quiet:.1f} s, the lanes close the gap")
            elif pos in self.suspect and quiet <= float(c["silent_s"]):
                self.suspect.discard(pos)
                self.log(t, f"S{pos[1]}'s drone {n[-2:]} is heard again: the lanes go back")
        for pos in list(self.suspect):
            if pos not in self.holder:                    # (declared lost meanwhile: now it is "vacant")
                self.suspect.discard(pos)

    def respace(self, t, i_new):
        """Move the lanes to where they should be now, if they are not there (one checked change)."""
        c, geo = self.c, self.geo
        if not c.get("respace", False) or t < self._respace_next:
            return
        target = self.lane_targets(self.lanes_absent(t))
        cur = {k: float(geo.lane_xt[k][-1]) for k in target}
        moves = {k: target[k] - cur[k] for k in target if abs(target[k] - cur[k]) > 0.05}
        if not moves:
            return
        v = float(c.get("respace_mps", 5.0))
        ts = self.ts
        i_a = i_new
        ramp = np.clip((ts[i_a:] - ts[i_a]) * v, 0.0, None)
        new_xt, cands = {}, {}
        for k, d in moves.items():
            xt = geo.lane_xt[k].copy()
            xt[i_a:] = cur[k] + np.sign(d) * np.minimum(abs(d), ramp)
            new_xt[k] = xt
            delta = xt - geo.lane_xt[k]                    # (n,) how far this lane's x moves, per grid step
            pos = ("surveyor", k)
            n = self.holder.get(pos)
            if n is not None:
                cand = self.R[n].copy()
                cand[i_a:, 0] += delta[i_a:]
                cands[n] = cand
            for j in self.jobs:                           # a spare for this lane moves with it once it is near it
                if j["pos"] == pos and j["state"] in ("out", "above") and j.get("spare") and j["spare"] not in cands:
                    m = j["spare"]
                    cand = self.R[m].copy()
                    near = np.nonzero(np.abs(cand[i_a:, 0] - geo.lane_xt[k][i_a:]) <= 1.5 * geo.half_lane)[0]
                    if len(near):
                        # (from where it is near its lane it slides the same way at the same speed)
                        a = i_a + int(near[0])
                        cand[a:, 0] += np.sign(d) * np.minimum(abs(d), np.clip((ts[a:] - ts[a]) * v, 0.0, None))
                        cands[m] = cand
        if cands:
            names = list(cands)
            first = names[0]
            ok, why = self.chk.ok(first, cands[first], i_a, self.n, also={m: cands[m] for m in names[1:]})
            if not ok:
                self._respace_next = t + float(c.get("retry_s", 3.0))
                self.chk.count("respace", why)
                if self._respace_why != why:
                    self._respace_why = why
                    self.log(t, f"  (RESPACE refused: {why})")
                return
            for m in names:
                self.commit(m, cands[m], i_a)
        for k, xt in new_xt.items():
            geo.lane_xt[k] = xt
            self.plan.lane_x[k] = float(xt[-1])            # (T9's builders: flights built from now on)
        geo.invalidate()
        self._over.clear()
        self.sp._core_cache.clear()
        self.sp._ride_cache.clear()
        self._respace_why = None
        self.metrics["respaces"] = self.metrics.get("respaces", 0) + 1
        sp_now = sorted(set(round(b - a, 1) for a, b in zip(sorted(target.values()), sorted(target.values())[1:])))
        self.log(t, f"RESPACE: {len(target)} lanes, {'/'.join(str(s) for s in sp_now)} m apart, "
                    f"{len(moves)} lanes slide up to {max(abs(d) for d in moves.values()):.0f} m")
