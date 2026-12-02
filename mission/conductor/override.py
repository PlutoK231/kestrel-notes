"""
override.py - the conductor's EMERGENCY OVERRIDE (T10 Review 2 item 1b; owner's idea, 1 Dec).

Normal grants keep the commit rule (R2): what was streamed is never changed. The ONE exception
is here. When a drone X is off its track (heard more than override_off_m from where its track says it is) or
silent, every drone Y whose own track would bring it into X's DANGER ZONE within the
next snip_s gets a new track that replaces the part already sent:

    danger zone   where X can be: a ball at its last heard position, growing by
                  override_grow_mps every second since then
    endangered    Y's track comes within R_SAFE + the margin of that zone inside snip_s
    the new track Y slows to a stop on its own path (the same path, flown later), stands for a
                  hold time, then flies on, late by that much - if standing keeps it further
                  from the danger zone than flying on does (a drone flying AWAY is left alone)

The conditions (Review 2):
 (i)   the new track starts from where Y is (its place on its own track now; a Y that is itself
       off its track is not overridden: lateness() re-times it) and is flyable (it only slows);
 (ii)  an override may arrive late or be lost: until Y confirms it (heartbeat track_seq) or the
       replaced part is over, Y's OLD track stays in the checker as a "ghost" beside the new one,
       so every other grant and override is checked against both;
 (iii) the follower takes the newest TRACK by sequence; the stream sends it this very tick;
 (iv)  every override is counted and logged with its cause.
An override is the safety net, not a plan. It is checked for separation against everything
committed (and the ghosts) to the end of the mission; first with the delay made up afterwards
(the drone flies its own path a little faster until it is back on its old track, where that is
flyable), then with the delay kept. If neither passes, a stand that is at least clean for the
next override_near_s is sent and counted as "override_unchecked"; if not even that, nothing.
"""
import math

import numpy as np

AIR = ("out", "work", "home", "descend")


class Override:
    """Mixed into the Conductor."""

    def _warp(self, name, i0, hold_s, ramp_s, catch=0.0):
        """`name`'s track from grid step i0: slow to a stop over ramp_s, stand hold_s, speed up
        over ramp_s, then the old track late by (hold_s + ramp_s). Same path. catch > 0: after
        that it flies its path (1 + catch) times as fast until the delay is gone, so the far
        future is the old track again (only where the check finds that flyable)."""
        dt, n = self.g.dt, self.n
        idx = np.arange(i0, n)
        tau = (idx - i0) * dt
        # the speed along the old track as a share of its own: 1 -> 0 over ramp, 0, 0 -> 1 over ramp
        rate = np.where(tau < ramp_s, 1.0 - tau / ramp_s,
                        np.where(tau < ramp_s + hold_s, 0.0, np.minimum(1.0, (tau - ramp_s - hold_s) / ramp_s)))
        if catch > 0.0:
            t1 = 2.0 * ramp_s + hold_s
            rate = np.where((tau >= t1) & (tau < t1 + (ramp_s + hold_s) / catch), 1.0 + catch, rate)
        src = np.minimum(i0 + np.concatenate([[0.0], np.cumsum(rate[:-1])]), idx.astype(float))
        lo = np.minimum(np.floor(src).astype(int), n - 1)
        w = (src - lo)[:, None]
        R = self.R[name]
        cand = R.copy()
        cand[i0:] = R[lo] * (1 - w) + R[np.minimum(lo + 1, n - 1)] * w
        return cand

    def _margin(self, track, i0, i1, x):
        """How far `track` stays from X's danger zone over grid steps [i0, i1) (negative = can be
        inside). x = (last heard position, its time, cause): the zone is a ball at that position
        that grows by override_grow_mps every second since it was heard."""
        p, t_p = x[0], x[1]
        tau = np.maximum(0.0, self.ts[i0:i1] - t_p)
        return float((np.linalg.norm(track[i0:i1] - p[None, :], axis=1) - float(self.c["override_grow_mps"]) * tau).min())

    def override(self, t, hb):
        """Called every tick after hear(). Returns the names overridden this tick."""
        c = self.c
        if not c.get("override", False):
            return []
        off_m = float(c["override_off_m"])
        i0 = self.i(t) + 1                               # (the first grid step after now)
        i1 = min(self.n, self.i(t + self.snip) + 1)
        # ghosts whose replaced part is over, or whose drone confirmed the new TRACK
        for y in list(self.pending):
            pd = self.pending[y]
            if hb.get(y, {}).get("track_seq", -1) >= pd["seq"] or i0 > pd["b"]:
                self.pending.pop(y)
                self.chk.ghosts.pop(y, None)
        # 1. who is off its track (X), and where it was last heard
        xs = {}
        for n in self.names:
            if self.state[n] not in AIR:
                continue
            h = hb.get(n)
            if h is not None and "pos" in h:
                th = float(h.get("t", t))
                p = np.asarray(h["pos"], float)
                self.last_pos[n] = (p, th)
                # (a drone that was itself just told to stand is braking onto its new track:
                #  not a danger of its own)
                if p[2] > self.chk.air_z and np.linalg.norm(p - self.R[n][self.i(th)]) > off_m \
                        and t > self.ovr_until.get(n, 0.0) + float(c["override_settle_s"]):
                    xs[n] = (p, th, "off its track")
            elif n in self.silent and n in self.last_pos:
                xs[n] = (*self.last_pos[n], "silent")
        if not xs:
            return []
        done = []
        ramp = float(c["override_ramp_s"])
        budget = int(c["override_checks_per_tick"])      # (whole-future checks per tick: tick time)
        for y in self.names:
            if budget <= 0:
                self.metrics["override_budget_out"] = self.metrics.get("override_budget_out", 0) + 1
                break
            if y in xs or self.state[y] not in AIR or t < self.ovr_until.get(y, 0.0):
                continue
            if not (self.R[y][i0:i1, 2] > self.chk.air_z).any():
                continue
            # 2. is Y endangered by some X, and would standing be better than flying on?
            worst = None
            for x, xv in xs.items():
                m_keep = self._margin(self.R[y], i0, i1, xv)
                if m_keep < self.chk.sep_m and (worst is None or m_keep < worst[0]):
                    worst = (m_keep, x, xv[0], xv[1], xv[2])
            if worst is None:
                continue
            m_keep, x, p, th, cause = worst
            best = None
            near = min(self.n, i1 + int(float(c["override_near_s"]) / self.g.dt))
            for hold, catch in [(h, k) for h in c["override_holds_s"] for k in (float(c["override_catch"]), 0.0)]:
                cand = self._warp(y, i0 - 1, float(hold), ramp, catch)
                m = min(self._margin(cand, i0, i1, xv) for xv in xs.values())
                if m <= m_keep + float(c["override_gain_m"]):
                    continue                              # (standing is no better: flying on is left alone)
                if budget <= 0:
                    break
                budget -= 1
                ok, why = self.chk.ok(y, cand, i0, self.n, radio=False, flyable=catch > 0.0, join=False, ignore=tuple(xs))
                if ok:
                    best = (cand, hold, m, True, None)
                    break
                # not clean to the end of the mission: acceptable only if clean near at hand
                if best is None and catch == 0.0 and \
                        self.chk.ok(y, cand, i0, near, radio=False, flyable=False, ignore=tuple(xs))[0]:
                    best = (cand, hold, m, False, why)
            if best is None:
                continue
            cand, hold, m, checked, why = best
            # 3. replace the sent part (the exception to the commit rule), keep the old as a ghost
            old = self.R[y].copy()
            self.R[y][i0:] = cand[i0:]
            self.chk.load(self.R)
            self.pending[y] = {"seq": self.seq[y] + 1, "b": max(i1, self.sent[y] + 1)}
            self.chk.ghosts[y] = (old, i0, self.pending[y]["b"] + 1)
            self.ovr_until[y] = t + ramp + float(hold)
            self.metrics["overrides"] = self.metrics.get("overrides", 0) + 1
            if not checked:
                self.metrics["override_unchecked"] = self.metrics.get("override_unchecked", 0) + 1
            self.chk.count("override", cause)
            self.log(t, f"OVERRIDE {y[-2:]}: stands {hold:g} s on its path ({x[-2:]} is {cause}, "
                        f"{np.linalg.norm(self.R[y][i0] - p):.0f} m away; margin {m_keep:.0f} -> {m:.0f} m)"
                        + ("" if checked else f" [not fully checked: {why}]"))
            done.append(y)
        return done


class Rejoin:
    """T10-A20 (Review 2: the hand-over between Dev 2's "hold, never chase" follower and the
    conductor). A drone that reports HOLDING is standing still somewhere on (or near) its path
    while its committed track runs on without it. The plan must be made true again AT ONCE, from
    where the drone is, not 6 s later: so this, like the override, replaces the sent part of
    that drone's own track (the old one stays in the checker as a ghost until it confirms).

    Its new track: stand where it is for a wait, fly to the nearest point of its own path (if it
    is off it), then fly that path on, late (the delay made up afterwards where flyable). The
    first wait that passes the full check is taken. If none passes, the truth is committed all
    the same - it STANDS where it is, for ever - and the path is kept so every few seconds a way
    on is tried again. Landing times, pad windows and its job's handover time move with it."""

    def _follow(self, path, j0, p, i0, wait_s, catch):
        """A track from grid step i0: at p for wait_s, to path[j0] at rejoin_join_mps, then along
        `path` from j0 (ramping up over override_ramp_s; (1 + catch) x until back on time, never
        ahead of the path's own times). Returns (track from i0, final delay in grid steps)."""
        c, dt, n = self.c, self.g.dt, self.n
        idx = np.arange(i0, n)
        tau = (idx - i0) * dt
        d = float(np.linalg.norm(path[j0] - p))
        join_s = d / float(c["rejoin_join_mps"])
        t1, ramp = wait_s + join_s, float(c["override_ramp_s"])
        rate = np.clip((tau - t1) / ramp, 0.0, 1.0)
        src = np.empty(len(idx))
        s = float(j0)
        for k in range(len(idx)):                         # (the catch-up stops when it is back on time)
            src[k] = s
            r = rate[k]
            if catch > 0.0 and r >= 1.0 and s < idx[k] - 1e-9:
                r = min(1.0 + catch, 1.0 + (idx[k] - s))
            s = min(s + r, float(idx[min(k + 1, len(idx) - 1)]))
        lo = np.minimum(np.floor(src).astype(int), n - 1)
        w = (src - lo)[:, None]
        out = path[lo] * (1 - w) + path[np.minimum(lo + 1, n - 1)] * w
        pre = tau < t1                                     # standing, then the short leg onto the path
        f = np.clip((tau[pre] - wait_s) / max(join_s, 1e-9), 0.0, 1.0)[:, None]
        out[pre] = p[None, :] * (1 - f) + path[j0][None, :] * f
        return out, float(idx[-1] - src[-1])

    def stand_home(self, t):
        """A drone that has stood for stand_home_s with no way on along its old path gets a FRESH
        track from where it is: straight up to the HOME layer, home to a hold fix (the builder a
        recalled spare uses). A normal grant: its standing track is the truth, so the commit rule
        holds. A spare's job is planned again with another spare. Workers are left to rejoin()."""
        c = self.c
        i_new = self.i(t + self.snip)
        for n in list(self.path_of):
            keep = self.path_of[n]
            keep.setdefault("since", t)
            if t - keep["since"] < float(c["stand_home_s"]) or self.state[n] not in ("out", "home") \
                    or t < keep.get("home_try", 0.0):
                continue
            keep["home_try"] = t + float(c["rejoin_retry_s"])
            fixes = ([self.fix_of[n]] if n in self.fix_of else []) + self.free_fixes()
            for fix in fixes[:3]:
                try:
                    cand, t_fix = self.out_home_track(n, self.ts[i_new], fix)
                except Exception:
                    break
                if not self.repair(cand, i_new, self.i(t_fix) + 2):
                    continue
                ok, why = self.chk.ok(n, cand, i_new, self.n)
                if not ok:
                    continue
                self.commit(n, cand, i_new)
                job = next((j for j in self.jobs if j.get("spare") == n and j["state"] in ("out", "above")), None)
                if job is not None:
                    job.update(state="planned", spare=None, H0=None, last_why=None)
                    job.pop("recalling", None)
                self.state[n] = "home"
                self.fix_of[n] = fix
                self.path_of.pop(n)
                self.metrics["stand_home"] = self.metrics.get("stand_home", 0) + 1
                self.log(t, f"STAND-HOME {n[-2:]}: no way on along its old path; home from where it is to fix {fix}")
                break

    def rejoin(self, t, hb):
        """Called every tick after the override. Returns the names given a new track."""
        c = self.c
        done = []
        if not c.get("rejoin", False):
            return done
        self.stand_home(t)
        i0 = self.i(t) + 1
        budget = int(c["rejoin_checks_per_tick"])
        for n, h in hb.items():
            if self.state.get(n) not in AIR or not h.get("holding") or "pos" not in h:
                continue
            if t < self.rejoin_try.get(n, 0.0):
                continue
            p, th = np.asarray(h["pos"], float), float(h.get("t", t))
            if p[2] <= self.chk.air_z:
                continue
            if self.state[n] == "work" and n in self.pos_of and c.get("rejoin_work", False):
                # a WORKER (it holds a place: the relay line and the sweep hang on it) never
                # stands: it flies straight back to its place from where it is - speeding up at
                # the autopilot's own acceleration, no faster than rejoin_work_mps
                P = self.geo.place(self.pos_of[n])
                cand = self.R[n].copy()
                q, v, dt = p.copy(), float(c["rejoin_work_mps"]), self.g.dt
                acc = float(self.cfg["accel_mps2"])
                for i in range(i0, self.n):
                    d = P[i] - q
                    dist = float(np.linalg.norm(d))
                    step = min(v, acc * (i - i0 + 1) * dt) * dt
                    if dist <= step:
                        cand[i:] = P[i:]
                        break
                    q = q + d * (step / dist)
                    cand[i] = q
                ok, why = self.chk.ok(n, cand, i0, self.n, radio_step=8, join=False, flyable=False)
                old = self.R[n].copy()
                self.R[n][i0:] = cand[i0:]
                self.chk.load(self.R)
                self.pending[n] = {"seq": self.seq[n] + 1, "b": max(self.i(t + self.snip) + 1, self.sent[n] + 1)}
                self.chk.ghosts[n] = (old, i0, self.pending[n]["b"] + 1)
                self.rejoin_try[n] = t + float(c["rejoin_retry_s"])
                self.metrics["rejoin_work"] = self.metrics.get("rejoin_work", 0) + 1
                if not ok:
                    self.metrics["rejoin_work_unchecked"] = self.metrics.get("rejoin_work_unchecked", 0) + 1
                self.log(t, f"BACK-TO-PLACE {n[-2:]}: was holding {np.linalg.norm(p - old[self.i(th)]):.0f} m from its place; "
                            f"flies back to it" + ("" if ok else f" [check: {why}]"))
                done.append(n)
                continue
            keep = self.path_of.get(n)
            path = keep["path"] if keep else self.R[n]
            # the nearest point of its own path that it has not passed yet (it is behind, never ahead)
            hi = self.i(th) + 1
            lo = keep["j"] if keep else max(0, hi - int(float(c["rejoin_back_s"]) / self.g.dt))
            lo = min(lo, hi - 1)
            j0 = lo + int(np.argmin(np.linalg.norm(path[lo:hi] - p, axis=1)))
            job = next((j for j in self.jobs if j.get("spare") == n and j["state"] in ("out", "above")), None)
            base = keep or dict(path=path.copy(), j=j0, arrive=job["arrive"] if job else None,
                                land=self.land_t.get(n))
            got = None
            for wait, catch in [(w, k) for w in c["rejoin_waits_s"] for k in (float(c["override_catch"]), 0.0)]:
                if budget <= 0:
                    break
                budget -= 1
                trk, delay = self._follow(base["path"], j0, p, i0, float(wait), catch)
                cand = self.R[n].copy()
                cand[i0:] = trk
                # (a spare's wait beside is certified only so far ahead, R6: the same part of its
                #  path is checked, moved by the delay; the rest stays R6's business)
                lim = self.n if job is None else min(self.n, max(i0 + 1, job["cert_to"] + int(math.ceil(delay)) + 1))
                ok, why = self.chk.ok(n, cand, i0, lim, radio_step=8, join=False, flyable=catch > 0.0)
                if ok:
                    got = (cand, delay, wait, lim)
                    break
            old = self.R[n].copy()
            if got is not None:
                cand, delay, wait, lim = got
                self.path_of.pop(n, None)
                self.metrics["rejoin_retimed"] = self.metrics.get("rejoin_retimed", 0) + 1
                self.log(t, f"REJOIN-PATH {n[-2:]}: was holding {np.linalg.norm(p - old[self.i(th)]):.0f} m off its track; "
                            f"flies its path on from where it is after {wait:g} s, {delay * self.g.dt:.0f} s late")
                d_s = delay * self.g.dt
            else:
                cand = self.R[n].copy()
                cand[i0:] = p
                base["j"] = j0
                first = n not in self.path_of
                self.path_of[n] = base
                d_s = None
                if first:
                    self.metrics["rejoin_stands"] = self.metrics.get("rejoin_stands", 0) + 1
                    self.chk.count("rejoin_path", why)
                    self.log(t, f"STAND {n[-2:]}: holding, and no way on along its path passes yet ({why}): "
                                f"its track is now where it is")
            self.R[n][i0:] = cand[i0:]
            self.chk.load(self.R)
            self.pending[n] = {"seq": self.seq[n] + 1, "b": max(self.i(t + self.snip) + 1, self.sent[n] + 1)}
            self.chk.ghosts[n] = (old, i0, self.pending[n]["b"] + 1)
            self.rejoin_try[n] = t + float(c["rejoin_retry_s"])
            # what hangs on its timing moves with it
            far = 1e9
            if self.state[n] == "descend" and base["land"] is not None:
                self.land_t[n] = far if d_s is None else base["land"] + d_s
                for k, (pad, a, b, m) in enumerate(self.ops):
                    if m == n and b >= t:
                        self.ops[k] = (pad, a, far if d_s is None else max(b, base["land"] + d_s + float(c["land_max_s"])), m)
            if job is not None and base["arrive"] is not None:
                job["arrive"] = far if d_s is None else base["arrive"] + d_s
                job["H"] = far if d_s is None else max(job["H"] if job["H"] < far else 0.0, job["arrive"] + self.sc.settle + self.sc.handover_s)
                job["cert_to"] = i0 if d_s is None else lim
            done.append(n)
        return done
