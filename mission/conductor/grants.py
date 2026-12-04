"""
grants.py - what the conductor may change, and how each change is built and checked (design 4).

Every change of any drone's future is one of these GRANTS. Each builds a candidate track with
T9's own flight builders (mission/swap_plan.py), asks the ONE check (checks.Checker.ok) and
commits only on a pass. A refused grant changes nothing: the drone keeps the safe wait its track
already ends in (R3, R5) and the grant is asked again later.

    LIFT      pad -> climb -> corridor at the OUT layer -> ride -> down beside its worker
    HANDOVER  the spare slides into the place; the tired drone climbs, rides home and holds at a
              free HOLD FIX (both futures checked together, to the end of the mission)
    DESCENT   hold fix -> over a free pad -> guided descent -> LAND (the track carries the flag)
    RECALL    mission end: a worker (or a spare that is out) home to a free hold fix
    R6        a wait beside is certified a little ahead every tick; if it cannot be, the spare
              RETREATS up to the OUT layer, and REJOINS later

The track builders are at the top; they only make arrays and never commit.
Mixed into the Conductor (uses its geo, sp, sc, c, chk, R, state, ...).
"""
import math

import numpy as np

from mission.conductor.checks import smooth_jumps


def _kind(reason):
    return (reason or "?").split(" ")[0]


class Grants:

    # ================================================================== track builders
    def shape(self, name, cand):
        """T10-A22 (Review 2: the plan must be flyable). A builder's track can ask for a speed
        change in one grid step (standing -> 9.5 m/s when a spare leaves its waiting point; a
        climb that starts at 5 m/s): no drone can do that, it falls behind and can make it up
        only at the 0.5 m/s between cruise and the cap. So every built track is smoothed before
        it is checked: each point from where the track differs from the committed one becomes
        the mean of the points shape_window_s around it. Speeds never go up; a speed step
        becomes a ramp over the window; a standing wait stays where it is; corners are rounded
        (the check sees the rounded track)."""
        h = int(round(float(self.c.get("shape_window_s", 0.0)) / self.g.dt)) // 2
        if h < 1:
            return cand
        diff = np.nonzero(np.abs(cand - self.R[name]).max(axis=1) > 1e-9)[0]
        if not len(diff):
            return cand
        # the smoothing may reach back half a window before the first changed point, but never
        # into what was streamed (the commit rule); right after that limit the window opens up
        # from nothing, so the track stays joined to what the drone already has
        lo = max(self.sent[name] + 1, int(diff[0]) - h, 0)
        n = self.n
        idx = np.arange(lo, n)
        hw = np.minimum(h, idx - lo)
        hw = np.minimum(hw, n - 1 - idx)
        cs = np.cumsum(np.concatenate([np.zeros((1, 3)), cand]), axis=0)
        out = cand.copy()
        out[lo:] = (cs[idx + hw + 1] - cs[idx - hw]) / (2 * hw + 1)[:, None]
        # T12-5 (T10 Review 3 item 1b): a hairpin in a ride (9.5 m/s one way, 9.5 m/s back within
        # two seconds) is still 4.8 m/s^2 after the 4 s window: no drone flies that, it ran 14 m
        # wide, held, and was left standing. Where the smoothed track still asks for more than
        # shape_accel_mps2 sideways, the window there is doubled (it widens and narrows by one
        # grid step per point, so the track stays smooth), once.
        a_lim = float(self.c.get("shape_accel_mps2", 0.0))
        if a_lim > 0 and len(idx) > 4:
            acc = np.linalg.norm(out[lo + 2:, :2] - 2 * out[lo + 1:-1, :2] + out[lo:-2, :2], axis=1) / self.g.dt ** 2
            bad = np.nonzero(acc > a_lim)[0] + 1                  # (positions in idx)
            if len(bad):
                k = np.arange(len(idx))
                j = np.searchsorted(bad, k)
                d = np.minimum(np.abs(k - bad[np.clip(j, 0, len(bad) - 1)]), np.abs(k - bad[np.clip(j - 1, 0, len(bad) - 1)]))
                # 2h at the bend and as far around it as that window reaches (2h steps), then back to
                # h one step per point: the window only changes size where the track is straight,
                # so changing it moves nothing there
                hw2 = h + np.clip(3 * h - d, 0, h)
                hw2 = np.minimum(np.minimum(hw2, idx - lo), n - 1 - idx)
                out[lo:] = (cs[idx + hw2 + 1] - cs[idx - hw2]) / (2 * hw2 + 1)[:, None]
        return out

    def spare_track(self, name, pos, side, t_lift, H, opt=(0.0, 0.0), pad=None):
        """A spare's flight: pad -> climb -> corridor at the OUT layer -> ride -> down beside the
        worker of `pos` by H -> beside it from then on. Returns (track, arrival time)."""
        sp, sc = self.sp, self.sc
        pad = pad or self.pad[name]
        L = t_lift - sc.overhead                      # T9's builders count the arming overhead from L;
        from mission.planner import PlanError
        try:
            if pos[0] == "surveyor":                  # here the drone is already armed (prepare step)
                tr, info = sp.spare_surveyor_track(name, pos[1], pad, L, H, 0.0, side=side * self.geo.half_lane,
                                                   lock_dx=float(opt[0]), wait_back=float(opt[1]))
            else:
                tr, info = sp.spare_relay_track(name, pos[1], pad, L, H, side=side[0], side_deg=side[1])
        except PlanError:                             # (T9's rider finds no ride from this moment: no track)
            return self.R[name].copy(), math.inf
        cand = self.R[name].copy()
        k = min(self.i(H), tr.i1)
        if k <= tr.i0:
            return cand, math.inf
        cand[tr.i0:k] = tr.xyz[:k - tr.i0]
        cand[k:] = self.geo.beside(pos, side)[k:]
        return self.shape(name, cand), info.get("arrive_t", math.inf)

    def _legs_to_fix(self, name, i0, pts, t_exit, corners, fix):
        """Put the home ride `pts` (from grid step i0) into `name`'s track, then straight legs at
        the HOME layer from the ride's end through `corners` to hold fix `fix`; hold there for
        ever. Returns (track, arrival time at the fix)."""
        from mission.mission_plan import start_stop_time
        from mission.swap_plan import leg_xy
        sc, n, ts = self.sc, self.n, self.ts
        cand = self.R[name].copy()
        P = np.array(pts, float).reshape(-1, 3)[:max(0, n - i0)]
        if len(P):
            cand[i0:i0 + len(P)] = P
        q = self.geo.fix_xy(fix) if isinstance(fix, int) else fix
        legs_pts = list(corners) + [q]
        if self.c.get("home_centre_line") and isinstance(fix, int):
            # Review 1 item 4: the last leg home runs along the corridor's centre line (y = 0);
            # the fixes sit off it. Join the centre line at 45 degrees, fly along it to the
            # fix's x, then across to the fix. (A fix east of the joining point: straight there.)
            last = corners[-1]
            join_x = last[0] - abs(last[1])
            if join_x > q[0] + 1.0:
                legs_pts = list(corners) + ([(join_x, 0.0)] if abs(last[1]) > 1.0 else []) + [(q[0], 0.0), q]
        # T12-20: the legs to a hold fix no faster than fix_leg_mps (the pad field is beside the west
        # fence: a drone arriving at 12-14 m/s toward it was braked by the speed governor's own fence
        # guard, harder than its track, fell 12 m behind and stopped)
        v_leg = min(sc.v, float(self.c.get("fix_leg_mps") or sc.v))
        legs = [start_stop_time(math.dist(a, b), v_leg, sc.start_a, sc.a) for a, b in zip(legs_pts, legs_pts[1:])]
        t_fix = t_exit + sum(legs)
        i = i0 + len(P)
        while i < n and ts[i] < t_fix:
            tt, k = ts[i] - t_exit, 0
            while k < len(legs) - 1 and tt > legs[k]:
                tt -= legs[k]
                k += 1
            x, y = leg_xy(legs_pts[k], legs_pts[k + 1], v_leg, sc.start_a, sc.a, tt)
            cand[i] = (x, y, sc.back_alt)
            i += 1
        cand[i:] = (q[0], q[1], sc.back_alt)
        return self.shape(name, cand), t_fix

    def relay_hold_core(self, key, H):
        """T10-A18 (Review 2 item 3b): the tired RELAY's climb with a pause. It climbs at H to just
        clear of its place (R_SAFE + the margin + relay_hold_clear_m above the work height), stays
        there over the place - still in radio reach, still relaying - until the new relay has
        slid into the place, then climbs on to the HOME layer and leaves as T9's builder has it.
        Returns T9's core (i0, points, time at the top, corners)."""
        from mission.conductor.geometry import start_stop
        sp, sc, g, ts, c = self.sp, self.sc, self.g, self.ts, self.c
        P = self.geo.place(("relay", key))
        z_hold = sc.alt + self.chk.sep_m + float(c["relay_hold_clear_m"])
        t_hold = H + (z_hold - sc.alt) / sc.climb
        t_in = sp.relay_slide_t(H) + start_stop(sc.relay_side_m, sc.slide_v, sc.slide_a) + float(c["relay_hold_extra_s"])
        t_go = max(t_hold, t_in)
        t_up = t_go + (sc.back_alt - z_hold) / sc.climb
        i0 = g.i(H) if g.t(g.i(H)) >= H - 1e-9 else g.i(H) + 1
        pts = []
        for i in range(i0, min(self.n - 1, g.i(t_up)) + 1):
            t = ts[i]
            z = sc.alt + (t - H) * sc.climb if t < t_hold else z_hold if t < t_go else min(sc.back_alt, z_hold + (t - t_go) * sc.climb)
            pts.append((float(P[i, 0]), float(P[i, 1]), z))
        p_up = (pts[-1][0], pts[-1][1])
        corners = [p_up]
        if p_up[0] > -250.0:                          # (as T9's tired_relay_track: T9-22, Rev 2)
            yc = max(-sc.home_exit_y, min(sc.home_exit_y, p_up[1]))
            if abs(p_up[1]) > sc.home_exit_y:
                corners.append((sc.west_x, yc))
            corners.append((sc.exit_x, yc))
        return i0, pts, g.t(i0 + len(pts)), corners

    def home_track(self, name, pos, H, fix, hold=False):
        """The tired worker of `pos` from H: T9's climb and ride home to the corridor, then legs
        at the HOME layer to hold fix `fix`; hold there. hold (relays): relay_hold_core's climb."""
        sp, sc = self.sp, self.sc
        if hold and pos[0] == "relay":
            return self._legs_to_fix(name, *self.relay_hold_core(pos[1], H), fix)
        dummy = (-356.0, 0.0)                         # (T9's builder wants a pad; only its part up to the corridor is used)
        if pos[0] == "surveyor":
            sp.tired_surveyor_track(name, pos[1], H, dummy)
            core = sp._core_cache[("S", pos[1], round(H, 3))]
        else:
            from mission.swap_plan import vrate
            zr = sp.ralt(pos[1])                          # (T12-9: the relay's own height; HOME may be below it)
            leave_t = H + min(sc.leave_dz, abs(sc.back_alt - zr)) / vrate(sc, zr, sc.back_alt)
            sp.tired_relay_track(name, pos[1], H, dummy, leave_t)
            core = sp._core_cache[("R", pos[1], round(H, 3), round(leave_t, 3))]
        i0, pts, t_exit, corners = core
        return self._legs_to_fix(name, i0, pts, t_exit, corners, fix)

    def out_home_track(self, name, t_go, fix):
        """A spare that is out (beside, above, or still riding) at the mission end: straight up
        where it is (still moving with what it follows) to the HOME layer, then T9's home ride
        from there and legs to hold fix `fix`."""
        sp, sc, g, ts = self.sp, self.sc, self.g, self.ts
        i_go = self.i(t_go)
        R = self.R[name]
        z0 = R[i_go, 2]
        from mission.swap_plan import vrate
        dz = sc.back_alt - z0                         # (T12-9: up or down to the HOME layer)
        vr = vrate(sc, z0, sc.back_alt)
        cand = R.copy()
        # T12-28: a relay's spare that waits STRAIGHT ABOVE its relay (the vertical handover) cannot
        # go down to the HOME layer where it is: the relay is in the way. It first steps
        # relay_side_m across the chain (T9's old beside point, clear of every relay), then down.
        # The side alternates with the time of the try, so a refused try is followed by the other.
        t_v = t_go
        job = next((j for j in self.jobs if j.get("spare") == name and j["state"] in ("out", "above")), None)
        if sc.relay_vertical and job is not None and job["pos"][0] == "relay" and dz < -1.0:
            key = job["pos"][1]
            P = self.geo.place(job["pos"])
            if np.hypot(*(R[i_go, :2] - P[i_go, :2])) < 6.0:
                from mission.conductor.geometry import start_stop
                from mission.mission_plan import start_stop_distance
                sign = 1.0 if int(round(t_go)) % 2 == 0 else -1.0
                T_s = start_stop(sc.relay_side_m, sc.slide_v, sc.slide_a)
                i_s = min(self.n - 1, self.i(t_go + T_s) + 1)
                for i in range(i_go, self.n):
                    f = min(1.0, start_stop_distance(ts[i] - t_go, sc.relay_side_m, sc.slide_v, sc.slide_a, sc.slide_a)
                            / sc.relay_side_m)
                    side = sp.relay_side_xy(i, key, sign, 0.0)
                    cand[i, :2] = (1.0 - f) * R[i, :2] + f * np.asarray(side, float)
                    if i > i_s + int((abs(dz) / vr + sc.top_settle + 4.0) / self.g.dt):
                        break
                t_v = t_go + T_s
        t_up = t_v + abs(dz) / vr + (sc.top_settle if abs(dz) > 1e-9 else 0.0)
        i_up = self.i(t_up)
        i_v = self.i(t_v)
        if abs(dz) > 1e-9:
            cand[i_v:i_up + 1, 2] = z0 + np.sign(dz) * np.minimum(abs(dz), np.clip(ts[i_v:i_up + 1] - t_v, 0.0, None) * vr)
        x, y = cand[i_up, :2]
        if x > sc.west_x - 12.0:                      # over the forest: T9's home ride to the corridor
            samples, r = sp._rider_samples("home", t_up, x, y, sc.west_x, vy=0.0)
            pts = [(sx, sy, sc.back_alt) for (_t, sx, sy) in samples]
            i0 = g.i(samples[0][0])
            c2, t_fix = self._legs_to_fix(name, i0, pts, r.t, [(r.x, r.y)], fix)
        else:                                         # already in the corridor: straight legs
            i0 = i_up + 1
            c2, t_fix = self._legs_to_fix(name, i0, [], ts[i_up], [(x, y)], fix)
        c2[:i0] = cand[:i0]
        return self.shape(name, c2), t_fix

    def slide_track(self, name, pos, side, H, base=None):
        """The spare from beside into the place, starting at H (T9's slide); the place from then on."""
        from mission.mission_plan import start_stop_distance, start_stop_time
        sp, sc, ts = self.sp, self.sc, self.ts
        cand = (self.R[name] if base is None else base).copy()
        # from where the spare IS on its own track (beside; or held inside the V, T10-A10)
        b, P = cand.copy(), self.geo.place(pos)
        if pos[0] == "relay" and sc.relay_vertical:
            # T12-13: straight down from the wait above, relay_vertical_lag_s after the old relay starts down
            i0 = self.i(H)
            t = ts[i0:]
            cand[i0:, :2] = P[i0:, :2]
            cand[i0:, 2] = np.clip(sc.out_alt - sc.descent * (t - H - sc.relay_vertical_lag), P[i0:, 2], sc.out_alt)
            return self.shape(name, cand)
        dist = self.geo.side_dist(pos)
        t_s = H + sc.slide_wait_s if pos[0] == "surveyor" else \
            sp.relay_slide_t(H, pos[1] if hasattr(sp, "relay_alt") else None)
        i0 = self.i(H)
        i_end = min(self.n, self.i(t_s + start_stop_time(dist, sc.slide_v, sc.slide_a, sc.slide_a)) + 2)
        for i in range(i0, i_end):
            f = min(1.0, start_stop_distance(ts[i] - t_s, dist, sc.slide_v, sc.slide_a, sc.slide_a) / dist) \
                if ts[i] > t_s else 0.0
            cand[i] = (1 - f) * b[i] + f * P[i]
        cand[i_end:] = P[i_end:]
        return self.shape(name, cand)

    def descent_track(self, name, q, pad, t_go, via=None):
        """From hold point q (at the HOME layer) at t_go: over to above `pad`, guided descent to
        land_from_m, then LAND (shown at its nominal rate; the pad is booked for the longest).
        Returns (track, t_low: below the pad's low height, t_land: the LAND flag, t_max: the
        latest touchdown)."""
        from mission.mission_plan import start_stop_time
        from mission.swap_plan import leg_xy
        sc, c, ts = self.sc, self.c, self.ts
        cand = self.R[name].copy()
        # (T12-42: via = a corner point: straight there first, then to the pad)
        wp = [q] + ([via] if via is not None else []) + [pad]
        Ts = [start_stop_time(math.dist(a, b), sc.queue_v, sc.queue_a, sc.queue_a) for a, b in zip(wp, wp[1:])]
        t_down = t_go + sum(Ts)
        T_desc = self.sp._descent_s(sc.back_alt - sc.land_from)
        t_lm = t_down + T_desc
        i = self.i(t_go)
        while i < self.n and ts[i] < t_down:
            tau, k = ts[i] - t_go, 0
            while k < len(Ts) - 1 and tau > Ts[k]:
                tau -= Ts[k]
                k += 1
            x, y = leg_xy(wp[k], wp[k + 1], sc.queue_v, sc.queue_a, sc.queue_a, tau)
            cand[i] = (x, y, sc.back_alt)
            i += 1
        t = ts[i:]
        z = np.where(t < t_lm, sc.back_alt - (sc.back_alt - sc.land_from) * (t - t_down) / T_desc,
                     np.maximum(0.0, sc.land_from * (1 - (t - t_lm) / float(c["land_nominal_s"]))))
        cand[i:, 0], cand[i:, 1], cand[i:, 2] = pad[0], pad[1], z
        t_low = t_down + T_desc * (sc.back_alt - sc.low_z) / (sc.back_alt - sc.land_from)
        return self.shape(name, cand), t_low, t_lm, t_lm + float(c["land_max_s"])

    def _above_xy(self, j):
        """(n, 2): where a retreated spare waits at the OUT layer: over the place (relay; inside
        the V) or over its beside point (lane)."""
        pos = j["pos"]
        if j.get("above_side") is not None:          # (T10-A11: it stepped aside, over a beside point)
            return self._over_side(pos, j["above_side"])
        return self.geo.place(pos)[:, :2] if pos[0] == "relay" else self.geo.beside(pos, j["side"])[:, :2]

    def _over_side(self, pos, side):
        """(n, 2): over the beside point of `side`, held inside the V. side = a side of the
        position, or (side, mode) with mode "y" | "x" (geometry.pull_inside)."""
        side, mode = side if (isinstance(side, tuple) and side[-1] in ("y", "x")) else (side, "y")
        key = (pos, tuple(side) if pos[0] == "relay" else side, mode)
        if key not in self._over:
            self._over[key] = self.geo.pull_inside(self.geo.beside(pos, side)[:, :2],
                                                   self.chk.fence_margin + float(self.c["retreat_inward_m"]), mode)
        return self._over[key]

    def sidestep_track(self, name, j, side, i1):
        """T10-A11: a spare waiting above (OUT layer) moves across, at that height, to over the
        beside point of `side` and waits there."""
        ts = self.ts
        cand = self.R[name].copy()
        target = self._over_side(j["pos"], side)
        dist = max(1.0, float(np.hypot(*(target[i1] - cand[i1, :2]))))
        f = self._slide_frac(i1, dist, ts[i1])[:, None]
        cand[i1:, :2] = (1 - f) * cand[i1:, :2] + f * target[i1:]
        return self.shape(name, cand)

    def _slide_frac(self, i1, dist, t_from):
        """(n - i1,) fraction 0..1 of a sideways move of `dist` m starting at t_from (slide speed)."""
        from mission.mission_plan import start_stop_distance
        sc, ts = self.sc, self.ts
        f = np.ones(self.n - i1)
        if dist <= 0:
            return f
        for k in range(self.n - i1):
            tt = ts[i1 + k] - t_from
            fk = start_stop_distance(tt, dist, sc.slide_v, sc.slide_a, sc.slide_a) / dist if tt > 0 else 0.0
            if fk >= 1.0:
                break
            f[k] = fk
        return f

    def retreat_track(self, name, j, i1, inward=False):
        """R6: from the committed point at grid step i1 straight up to the OUT layer (still
        following the beside point), then (relay) across to above the place; wait there.
        inward (T10 Review 1, the spare that left the corridor): where the beside point swings
        out of the V, the spare does not follow it: it is held at the V's edge (moved toward the
        centre line) while it climbs. The check decides whether that is far enough from the worker."""
        sc, ts = self.sc, self.ts
        cand = self.R[name].copy()
        z0 = cand[i1, 2]
        Tc = max(0.0, (sc.out_alt - z0) / sc.climb)
        b = self.R[name][i1:, :2]                     # (the track it has: riding, or beside)
        if inward:                                    # ("y" toward the centre line | "x" east into the forest)
            b = self.geo.pull_inside(b, self.chk.fence_margin + float(self.c["retreat_inward_m"]), inward)
        dist = sc.relay_side_m if j["pos"][0] == "relay" else 0.0
        f = (self._slide_frac(i1, dist, ts[i1] + Tc) if dist else np.zeros(self.n - i1))[:, None]
        cand[i1:, :2] = (1 - f) * b + f * self._above_xy(j)[i1:]
        # up to the OUT layer and never down again (a spare still at the OUT layer just stays there)
        cand[i1:, 2] = np.minimum(sc.out_alt, np.maximum.accumulate(
            np.maximum(self.R[name][i1:, 2], np.minimum(sc.out_alt, z0 + sc.climb * (ts[i1:] - ts[i1])))))
        return self.shape(name, cand)

    def rejoin_track(self, name, j, side, i1, H):
        """R6: from above (OUT layer) across to above the beside point of `side`, down to the
        work height in time for a handover at H; wait beside."""
        sc, ts = self.sc, self.ts
        cand = self.R[name].copy()
        dist = sc.relay_side_m if j["pos"][0] == "relay" else 0.0
        b = self.geo.beside(j["pos"], side)[i1:, :2]
        f = self._slide_frac(i1, dist, ts[i1])[:, None]
        cand[i1:, :2] = (1 - f) * self._above_xy(j)[i1:] + f * b
        za = self.sp.ralt(j["pos"][1]) if j["pos"][0] == "relay" else sc.alt     # (T12-9: a relay's own height)
        t_dn = H - sc.handover_s - sc.settle - (sc.out_alt - za) / sc.descent
        if j["pos"][0] == "relay" and sc.relay_vertical:
            t_dn = math.inf                               # (T12-13: it stays above until the handover itself)
        cand[i1:, 2] = np.clip(sc.out_alt - sc.descent * (ts[i1:] - t_dn), za, sc.out_alt)
        return self.shape(name, cand)

    def repair(self, cand, i_a, i_b):
        """Design L9: smooth the builders' jumps in [i_a, i_b) (config conductor.smooth_jumps).
        False if a jump could not be repaired."""
        c = self.c
        if not c.get("smooth_jumps", True):
            return True
        k = smooth_jumps(cand, i_a, i_b, self.g.dt, float(c["v_max_mps"]), float(c["smooth_v_mps"]), self.chk.air_z)
        if k > 0:
            self.metrics["jumps_smoothed"] = self.metrics.get("jumps_smoothed", 0) + k
        return k >= 0

    # ================================================================== free places
    def free_fixes(self):
        used = set(self.fix_of.values())
        return [k for k in range(self.n_fixes) if k not in used]      # (the end points behind them: the convoy's, T12-48)

    def free_pads(self):
        """Pads with no drone on them and none descending to them."""
        taken = {self.pad[m] for m in self.names if self.state[m] in ("ground", "prep")}
        taken |= {p for m, p in self.land_pad.items() if self.state[m] == "descend"}
        return [p for p in self.geo.all_pads if p not in taken]

    def _at_fix(self, n, i):
        if n not in self.fix_of:
            return False
        q = self.geo.fix_xy(self.fix_of[n])
        p = self.R[n][i]
        return abs(p[0] - q[0]) < 0.5 and abs(p[1] - q[1]) < 0.5

    # ================================================================== DESCENT (design 4.2)
    def grant_descents(self, t, i_new):
        """Drones waiting at a hold fix, oldest battery first: nearest free pad that passes."""
        hold = [n for n in self.names if self.state[n] == "home" and self._at_fix(n, i_new)]
        hold.sort(key=lambda m: self.takeoff[m])
        t_go = self.ts[i_new]
        # T10 Review 1 (tick time): at most descent_checks_per_tick whole-future checks per tick,
        # shared by the drones holding; each goes on with its next pads on the next tick
        self._desc_budget = int(self.c["descent_checks_per_tick"])
        share = max(2, -(-self._desc_budget // max(1, len(hold))))
        for n in hold:
            if self.state[n] != "home":
                continue                              # (went down in a joint descent this tick)
            if self._desc_budget <= 0:
                break
            q = self.geo.fix_xy(self.fix_of[n])
            pads = sorted(self.free_pads(), key=lambda p: math.dist(p, q))[:int(self.c["descent_pads"])]
            # T12-42: each pad straight, then the two L-shaped ways (y first, x first). The hold points
            # are exactly the separation apart: on the straight way to a pad between them a drone first
            # comes under it, so the last two or three waited for each other for ever.
            pads = [(p, None) for p in pads] + ([(p, v) for p in pads for v in ((q[0], p[1]), (p[0], q[1]))
                                                 if math.dist(v, q) > 1.0 and math.dist(v, p) > 1.0]
                                                if self.c.get("descent_corners", True) else [])
            k0 = self._desc_cur.get(n, 0) % max(1, len(pads))
            pads = pads[k0:] + pads[:k0]
            why, whys, mine = "no free pad", set(), share
            for pad, via in pads:
                if mine <= 0 or self._desc_budget <= 0:
                    break                             # (not refused: the other pads are tried next tick)
                self._desc_cur[n] = self._desc_cur.get(n, 0) + 1
                cand, t_low, t_lm, t_max = self.descent_track(n, q, pad, t_go, via)
                ok, why = self.chk.pad_ok(self.ops, n, pad, t_low, t_max)
                if ok:
                    mine -= 1
                    self._desc_budget -= 1
                    ok, why = self.chk.ok(n, cand, i_new, self.n)
                whys.add(_kind(why))
                if ok:
                    self.commit(n, cand, i_new)
                    self.ops.append((pad, t_low, t_max, n))
                    self.state[n] = "descend"
                    self.land_pad[n], self.land_t[n] = pad, t_lm
                    self.fix_of.pop(n)
                    self.metrics["grants_descent"] += 1
                    self.log(t, f"DESCENT {n[-2:]} to pad {pad}, LAND at {t_lm:.0f}")
                    break
            else:
                if "radio" in whys and self.joint_descent(n, t, i_new):
                    continue
                self.metrics["refused_descent"] += 1
                self.chk.count("descent", why)

    def joint_descent(self, n, t, i_new):
        """T10-A8: two drones at hold fixes can need each other: `n` (nearer the GCS) may not go
        down because the other one, further out at 74 m, reaches the GCS only through it - and the
        other one may not go down first because its way to the pads passes `n`. Then both
        descents are granted TOGETHER (two pads, both futures checked together)."""
        t_go = self.ts[i_new]
        q = self.geo.fix_xy(self.fix_of[n])
        others = [m for m in self.names if m != n and self.state[m] == "home" and self._at_fix(m, i_new)]
        pads = sorted(self.free_pads(), key=lambda p: math.dist(p, q))[:int(self.c["descent_pads"])]
        tried = 0
        # the other one starts a little later (it keeps its link while `n` is still in the air, and
        # must itself be low enough to reach the GCS before `n` touches down); this tick's delay
        # rotates so that every tick stays cheap (design 7.2 item 4)
        delay = (0.0, 8.0, 16.0, 24.0)[int(t) % 4]
        for m in others:
            qm = self.geo.fix_xy(self.fix_of[m])
            pads2 = sorted(pads, key=lambda p: math.dist(p, qm))
            for pad in pads[:4]:
                cand, t_low, t_lm, t_max = self.descent_track(n, q, pad, t_go)
                if not self.chk.pad_ok(self.ops, n, pad, t_low, t_max)[0]:
                    continue
                for pad2 in pads2:
                    if pad2 == pad or self._desc_budget < 2:
                        continue
                    cand2, t_low2, t_lm2, t_max2 = self.descent_track(m, qm, pad2, t_go + delay)
                    if not self.chk.pad_ok(self.ops + [(pad, t_low, t_max, n)], m, pad2, t_low2, t_max2)[0]:
                        continue
                    tried += 1
                    self._desc_budget -= 2
                    if self.chk.ok(n, cand, i_new, self.n, also={m: cand2})[0] and \
                            self.chk.ok(m, cand2, i_new, self.n, also={n: cand}, radio=False)[0]:
                        for (d, cd, pd, tl, tm, tx) in ((n, cand, pad, t_low, t_lm, t_max), (m, cand2, pad2, t_low2, t_lm2, t_max2)):
                            self.commit(d, cd, i_new)
                            self.ops.append((pd, tl, tx, d))
                            self.state[d] = "descend"
                            self.land_pad[d], self.land_t[d] = pd, tm
                            self.fix_of.pop(d)
                            self.metrics["grants_descent"] += 1
                        self.metrics["joint_descents"] = self.metrics.get("joint_descents", 0) + 1
                        self.log(t, f"DESCENT {n[-2:]} to pad {pad} and {m[-2:]} to pad {pad2} together (radio)")
                        return True
        return False

    # ================================================================== LIFT (design 4.1)
    def prepare_spares(self, t):
        """14 s before its planned lift a job's spare (the one ready longest) is told to arm and
        go GUIDED on its pad (the TRACK's ARM flag). No grant: nothing leaves the ground."""
        c = self.c
        if t >= self.t_end:
            return
        j = self.next_planned()
        if c.get("prep_by_lift_time", False):
            # T12-32: every planned job whose spare is DUE to arm (its handover less its trip out less
            # prep_lead_s) is a candidate, the one that must lift first goes first. Before, only the
            # job with the earliest HANDOVER was looked at: a far lane (lift 150 s ahead) waited behind
            # a relay (lift 50 s ahead) whose handover came a few seconds sooner, and was then armed
            # 100-150 s late.
            due = [(x["H"] - self.lead_for(x["pos"], x["H"]), x["num"], x) for x in self.jobs if x["state"] == "planned"]
            due = [d for d in due if t >= d[0] - float(c["prep_lead_s"])]
            over = j if (j is not None and c.get("overdue_first", False)
                         and t + self.lead_min(j["pos"]) > j["deadline"]) else None
            j = over or (min(due)[2] if due else None)
        if j is not None and t >= j["H"] - self.lead_for(j["pos"], j["H"]) - float(c["prep_lead_s"]):
            free = [n for n in self.names if self.state[n] == "ground" and self.ready_t[n] <= t]
            if self.nocam:                            # (T12-38: a lane only gets a drone with a camera)
                if j["pos"][0] == "surveyor":
                    free = [n for n in free if n not in self.nocam]
                else:
                    own = [n for n in free if n in self.nocam]
                    late = c.get("relay_cam_only_late_s")
                    if not own and late is not None and t + self.lead_min(j["pos"]) + float(late) <= j["deadline"]:
                        # T12-60: a relay's relief waits for a camera-free drone while its deadline allows:
                        # the one camera drone it took at about 1,100 s was missing when all eleven
                        # lanes needed relief (nine camera spares for eleven lanes, k86).
                        free = []
                    else:
                        free = own or free
            if not free:
                j["wait_spare"] = j.get("wait_spare", 0) + 1
            else:
                n = min(free, key=lambda m: (self.ready_t[m], m))
                self.state[n] = "prep"
                j.update(spare=n, state="prep", prep_t=t, lift_planned=j["H"] - self.lead_for(j["pos"], j["H"]), cursor=0)
        # a spare that does not report READY in time is put back (and another one taken)
        for j in self.jobs:
            if j["state"] == "prep" and not self.ready.get(j["spare"]) and t - j["prep_t"] > float(c["prep_timeout_s"]):
                n = j["spare"]
                self.state[n] = "ground"
                self.ready_t[n] = t + 60.0
                j.update(state="planned", spare=None)
                self.metrics["prep_timeouts"] = self.metrics.get("prep_timeouts", 0) + 1
                self.log(t, f"!! {n[-2:]} did not report READY in {c['prep_timeout_s']} s: another spare is taken")

    def _lift_options(self, pos, H):
        opts = [tuple(o) for o in self.c["ride_opts"]] if pos[0] == "surveyor" else [(0.0, 0.0)]
        dx = float(self.c.get("ride_lane_dx_m") or 0.0)
        if dx > 0 and pos[0] == "surveyor":
            # T12-30: every lane has its own place in the convoy. All spares of one sweep moment join
            # the scaled line at the same instant; with the same join point they flew the same path
            # 0-2 m apart, so only the first was granted and a far lane's lift was refused for 300-500 s.
            # Lane k joins k x ride_lane_dx_m further east (the far lanes ahead), then the old options.
            k = sorted(self.geo.plan.lane_x).index(pos[1])
            opts = [(k * dx, k * dx), (k * dx + 0.5 * dx, k * dx + 0.5 * dx)] + opts
        sides = self.geo.side_options(pos)
        if pos[0] == "surveyor" and self.c.get("lane_west_if_free", False) and len(sides) > 1:
            # T12-35: a lane's WEST waiting point is the next lane's own (east) one. It is used only
            # while that lane has no swap of its own coming (planned within lane_west_free_s, armed or
            # out): a spare waiting there blocked the west neighbour's lift for up to eight minutes.
            lanes = sorted(self.geo.plan.lane_x)
            k = lanes.index(pos[1])
            if k > 0:
                nb = ("surveyor", lanes[k - 1])
                soon = float(self.c.get("lane_west_free_s", 400.0))
                busy = any(j["pos"] == nb and (j["state"] in ("prep", "out", "above") or
                                               (j["state"] == "planned" and j["H"] < H + soon)) for j in self.jobs)
                if busy:
                    sides = [sd for sd in sides if sd != -1] or sides
        if pos[0] == "surveyor" and pos in self.vacant and \
                (self.c.get("respace", False) or getattr(self, "launching", False)):
            # (into an EMPTY lane from straight above: respace.py, and the launch, T12-36. A spare waiting
            #  half a lane to the side would break the next lane's radio when it slid into the place.)
            sides = [0]
        if pos[0] == "relay":
            # T10-A7: a wait beside a relay drifts out of the V as the chain swings. Try first the
            # side that stays inside the V longest after the planned handover time.
            # A side that stays inside for a whole swing of the line (two passes) stays inside for
            # ever: if there is one, only such sides are used (better to ask again than to take a
            # wait that R6 will have to rescue).
            cyc = 2.0 * self.sp.pass_s + 10.0
            dur = {sd: self._inside_for(pos, sd, H, cyc) for sd in sides}
            sides = sorted(sides, key=lambda sd: -dur[sd])
            if dur[sides[0]] >= cyc - 1.0:
                sides = [sd for sd in sides if dur[sd] >= cyc - 1.0]
        return [(side, opt, dh) for side in sides for opt in opts for dh in self.c["h_shifts_s"]]

    def _inside_for(self, pos, side, H, horizon_s=120.0):
        """How long (s, up to horizon_s) the wait beside `pos` on `side` stays inside the V from H."""
        a, b = self.i(H - 20.0), self.i(H + horizon_s)
        P = self.geo.beside(pos, side)[a:b]
        out = np.nonzero(~self.geo.inside_v(P[:, 0], P[:, 1], self.chk.fence_margin + 2.0))[0]
        if len(out) and out[0] <= self.i(H) - a:
            return -1.0                               # outside already before the handover
        return (out[0] if len(out) else len(P)) * self.g.dt

    def grant_lifts(self, t, i_new):
        # one budget of flight builds per tick for ALL waiting lifts (T10 Review 1: tick time);
        # a relay's flight costs lift_cost_relay builds (T9's relay builder is that much slower)
        self._lift_budget = int(self.c["options_per_tick"])
        # T10-A16 (Review 2 item 3a): the lifts go in the order of their battery deadlines. A job
        # whose lift is due and refused keeps the turn: a later job may not lift past it (its
        # spare would take the pad window, the ride or the beside point the earlier one needs).
        in_order = bool(self.c.get("lift_in_order", False))
        due = sorted((j for j in self.jobs if j["state"] == "prep" and self.ts[i_new] >= j["lift_planned"]),
                     key=lambda j: j["deadline"])
        # T12-22: a lift refused for lift_starve_s gets the way out to itself: no OTHER job lifts until
        # it has (the others kept taking its place in the queue of riders: one swap per seed ran
        # 600-900 s late while 20 later ones went past it). The longest-waiting one first.
        starve = float(self.c.get("lift_starve_s") or 0.0)
        if starve > 0:
            late = [j for j in due if self.ts[i_new] - j["lift_planned"] > starve and self.ready.get(j["spare"])]
            if late:
                due = [min(late, key=lambda j: j["lift_planned"])]
        for j in due:
            if j.get("launch") and self.c.get("launch_arm_ahead", False) and any(x.get("launch") and x["state"] == "prep" and x["num"] < j["num"] for x in self.jobs):
                continue                              # (T12-51: a launch lift never goes before an earlier place's)
            if self.ready.get(j["spare"]) and t >= j.get("next_try", 0.0) and \
                    (j.get("cursor", 0) > 0 or self.lift_is_timely(j["pos"], self.ts[i_new])):
                # T10-A17: a lift may be granted for a moment a little AHEAD (the spare stays on
                # its pad until then): that books the pad window and the way out before the next
                # landing takes them. Each round of options tries the next delay.
                delays = self.c.get("lift_delays_s", [0])
                dly = float(delays[j.get("round", 0) % len(delays)])
                if self.try_lift(j, t, self.ts[self.i(self.ts[i_new] + dly)], i_new) is False:
                    self.metrics["refused_lift"] += 1
                    j["round"] = j.get("round", 0) + 1
                    j["next_try"] = t + float(self.c["retry_s"])
            if in_order and j["state"] == "prep":
                break                                 # (still waiting: nobody lifts past it)

    def try_lift(self, j, t, t_lift, i_new):
        """The spare's whole flight to beside its worker and its wait there until the handover +
        check_tail_s, for each (side, ride option, handover shift): the first that passes is
        committed. At most options_per_tick candidates per tick (design 7.2 item 4): returns
        True (granted), False (every option refused: ask again after retry_s) or None (more
        options to try next tick)."""
        sc, c, n, pos = self.sc, self.c, j["spare"], j["pos"]
        rs = j["refusals"]
        hw = 0.5 * float(c.get("shape_window_s", 0.0))        # (the smoothed track is low half a window longer)
        low = (t_lift - hw, t_lift + sc.lift_hover + sc.low_z / sc.climb + hw)
        ok, why = self.chk.pad_ok(self.ops, n, self.pad[n], *low)
        if not ok:
            rs["pad"] = rs.get("pad", 0) + 1
            self.chk.count("lift", why)
            return False
        if j["cursor"] == 0 or "options" not in j:
            j["options"] = self._lift_options(pos, max(j["H"], t_lift + self.lead(pos)))
        options = j["options"]
        early = bool(c["early_down"]) and pos[0] == "surveyor"
        cost = int(c["lift_cost_relay"]) if pos[0] == "relay" else 1
        if j["cursor"] == 0:
            j["arrive_of"] = {}
        arrive_of = j.setdefault("arrive_of", {})    # (kept while this round of options lasts)
        while j["cursor"] < len(options) and self._lift_budget >= cost:
            side, opt, dh = options[j["cursor"]]
            if (side, opt) not in arrive_of:
                # when would it get there? (built for a handover far away: the earliest arrival)
                c0, arrive = self.spare_track(n, pos, side, t_lift, max(j["H"], t_lift + 600.0), opt)
                self._lift_budget -= cost
                H0 = max(j["H"], arrive + 8.0)
                if early and math.isfinite(arrive):
                    # the moment the rider is over its beside x: come down there (half a lane from
                    # both neighbouring workers) instead of waiting at the OUT layer on the scaled
                    # line, where every later rider to a lane further east must pass
                    bx = self.geo.beside(pos, side)[0, 0]
                    k = np.nonzero((np.abs(c0[i_new:, 0] - bx) < 1.0) & (c0[i_new:, 2] > sc.out_alt - 0.5))[0]
                    if len(k):
                        H0 = self.ts[i_new + int(k[0])] + (sc.out_alt - sc.alt) / sc.descent + sc.settle + sc.handover_s
                arrive_of[(side, opt)] = (arrive - t_lift, H0 - t_lift)
                if self._lift_budget < cost:
                    break                             # (this option's own flight is built next tick)
            j["cursor"] += 1
            arrive, H0 = (v + t_lift for v in arrive_of[(side, opt)])
            H0 = max(j["H"], H0)
            if not math.isfinite(arrive):
                self.chk.count("lift", "noride")
                continue
            Hb = H0 + dh                              # the track is built to be beside by Hb ...
            Hx = max(j["H"], Hb) if early else Hb      # ... the handover itself is not before the planned time
            cand, arr = self.spare_track(n, pos, side, t_lift, Hb, opt)
            self._lift_budget -= cost
            if not math.isfinite(arr) or arr > Hb - 2.0:
                continue
            wmax = float(c.get("relay_wait_max_s") or 0.0)
            if wmax > 0 and pos[0] == "relay" and pos not in self.vacant and Hx - arr > wmax:
                # T12-52: a relay's spare waits over its relay at the OUT layer, the height every
                # other spare flies out at, and relay column 5 is on lane 0's way out. Granted with
                # 58-106 s to wait there, it refused the lanes' lifts hundreds of times (k70 seed 4).
                # Not now: asked again later, when its trip ends nearer its handover.
                rs["early"] = rs.get("early", 0) + 1
                self.chk.count("lift", "early")
                continue
            i_b = min(self.n, self.i(Hx + float(c["check_tail_s"])))
            ok, why = (self.chk.ok(n, cand, i_new, i_b) if self.repair(cand, i_new, i_b) else (False, "fly jump"))
            if not ok:
                key = _kind(why) + (":" + self.state.get(why.split(" with ")[1].split(" ")[0], "?") if why.startswith("sep") else "")
                rs[key] = rs.get(key, 0) + 1
                self.chk.count("lift", why)
                continue
            self.commit(n, cand, i_new)
            self.ops.append((self.pad[n], low[0], low[1], n))
            self.state[n] = "out"
            self.takeoff[n] = t_lift
            self.sorties[n].append([t_lift, None])
            if Hx > j["H"] + 1:
                self.metrics["handover_shift_s"] = self.metrics.get("handover_shift_s", 0.0) + Hx - j["H"]
            j.update(state="out", side=side, H=Hx, lift=t_lift, arrive=arr, opt=opt, cert_to=i_b)
            if pos in self.vacant and pos[0] == "surveyor":
                # (respace.py) the lanes open the gap again as the spare, above it, starts down
                self.restore_at[pos] = Hx - float(c.get("restore_before_s", 14.0))
            self.metrics["grants_lift"] += 1
            self.log(t, f"LIFT {n[-2:]} for {fmt(pos)} side {side} H {Hx:.0f}")
            return True
        if j["cursor"] >= len(options):
            j["cursor"] = 0
            return False
        return None

    # ================================================================== HANDOVER (design 4.1b)
    def grant_handovers(self, t, i_new):
        """A HANDOVER is asked for from handover_early_s before its time (not only snip_s before):
        once it is granted the spare's future is its place for ever, so its wait beside needs no
        more certifying (R6's hole, design 7.2 item 1)."""
        early = float(self.c["handover_early_s"])
        for j in self.jobs:
            if j["state"] == "out" and j["pos"] in self.vacant and not j.get("recalling") and \
                    self.ts[i_new] >= j.get("arrive", math.inf) + 8.0:
                # (T12 Review 2 item 4) the place is EMPTY and its spare is there: it takes over now
                if not self.try_handover(j, t, i_new, self.ts[i_new]):
                    self.metrics["refused_handover"] += 1
                continue
            if j["state"] == "out" and not j.get("recalling") and j["pos"][0] == "relay" and \
                    self.c.get("relay_handover_on_arrival", False) and self.ts[i_new] < j["H"] - early and \
                    self.ts[i_new] >= j.get("arrive", math.inf) + float(self.c.get("relay_arrival_settle_s", 6.0)):
                # T12-49: a relay's spare that is in position hands over NOW. Its place moves with the
                # line, so it is lifted when the trip is short and then hovered above its relay, at the
                # OUT layer, for up to 100 s, moving across the lanes' way out: in seed 4 it refused the
                # lanes' lifts about 500 times and a lane's relief was 300 s late. The handover itself is
                # checked as any other (a refusal: it waits for its time, as before).
                if self.try_handover(j, t, i_new, self.ts[i_new]):
                    self.metrics["relay_early_handovers"] = self.metrics.get("relay_early_handovers", 0) + 1
                continue
            if j["state"] != "out" or j.get("recalling") or self.ts[i_new] < j["H"] - early:
                continue
            if not self.try_handover(j, t, i_new, max(j["H"], self.ts[i_new])):
                self.metrics["refused_handover"] += 1

    def try_handover(self, j, t, i_new, H):
        """Spare into the place at H, tired drone up and home to a free hold fix: both futures
        checked together to the end of the mission, radio included; committed together."""
        c = self.c
        n, pos = j["spare"], j["pos"]
        if pos not in self.holder:
            return self.try_takeover(j, t, i_new, H)   # (T12 Review 2 item 4: the place is empty, its drone was lost)
        old = self.holder[pos]
        rs = j["refusals"]
        i_h = self.i(H)
        cand_new = self.slide_track(n, pos, j["side"], H)
        why = "nofix"
        fine = self.i(H + float(c["handover_radio_fine_s"]))
        holds = (True, False) if (pos[0] == "relay" and c.get("relay_hold", False)) else (False,)
        for fix, hold in [(f, h) for f in self.free_fixes()[:int(c["options_per_tick"])] for h in holds]:
            try:
                cand_old, t_fix = self.home_track(old, pos, H, fix, hold)
            except Exception as e:                    # (T9's rider finds no ride home from this moment)
                why = f"noride {e}"
                continue
            if not self.repair(cand_old, i_h, self.i(t_fix) + 2):
                why = "fly jump"
                continue
            ok, why = self.chk.ok(old, cand_old, i_h, self.n, radio=False, ignore=(n,))
            if ok:
                ok, why = self.chk.ok(n, cand_new, i_h, self.n, also={old: cand_old})
                why = why and "new " + why
            if ok and fine > i_h:
                # T10-A18: the handover itself is checked for radio at EVERY grid step (the old
                # worker climbing away while the new one slides in can cut the line for a second,
                # between the samples of the normal check)
                ok, why = self.chk.ok(n, cand_new, i_h, fine, also={old: cand_old}, radio_step=1, fence=False, flyable=False)
                why = why and "new fine " + why
            if ok:
                self.commit(old, cand_old, i_h)
                self.commit(n, cand_new, i_h)
                self.state[old], self.state[n] = "home", "work"
                self.fix_of[old] = fix
                self.holder[pos] = n
                self.pos_of[n] = pos
                self.pos_of.pop(old, None)
                j.update(state="done", H_done=H, tired=old, fix=fix, held=hold)
                if H > self.deadline(old, pos):
                    self.metrics["jobs_late"] += 1
                self.metrics["grants_handover"] += 1
                self.log(t, f"HANDOVER {fmt(pos)} {old[-2:]} -> {n[-2:]} at {H:.0f}, fix {fix}")
                return True
            rs["ho " + _kind(why)] = rs.get("ho " + _kind(why), 0) + 1
        self.chk.count("handover", why)
        self.note(j, t, "handover", why)
        return False

    def try_takeover(self, j, t, i_new, H):
        """T12 Review 2 item 4: the spare takes a VACANT place (its drone was lost): the way in
        alone, checked like a handover's new drone, to the end of the mission, radio included."""
        n, pos = j["spare"], j["pos"]
        cand = self.slide_track(n, pos, j["side"], H)
        ok, why = self.chk.ok(n, cand, self.i(H), self.n)
        if not ok:
            j["refusals"]["take " + _kind(why)] = j["refusals"].get("take " + _kind(why), 0) + 1
            self.chk.count("takeover", why)
            self.note(j, t, "takeover", why)
            return False
        self.commit(n, cand, self.i(H))
        self.state[n] = "work"
        self.holder[pos] = n
        self.pos_of[n] = pos
        t_lost = self.vacant.pop(pos, t)
        j.update(state="done", H_done=H, tired=None, fix=None, held=False)
        self.metrics["grants_takeover"] = self.metrics.get("grants_takeover", 0) + 1
        self.log(t, f"TAKEOVER {fmt(pos)} by {n[-2:]} at {H:.0f} (empty for {H - t_lost:.0f} s)")
        return True

    def note(self, j, t, grant, why):
        """Log a job's refusal when its reason changes (who is in the way, in which state)."""
        who = why.split(" with ")[1].split(" ")[0] if " with " in (why or "") else None
        key = (grant, _kind(why), who)
        if j.get("last_why") != key:
            j["last_why"] = key
            self.log(t, f"  ({grant} for {fmt(j['pos'])} refused: {why}" + (f" [{who[-2:]} is {self.state[who]}]" if who else "") + ")")

    # ================================================================== R6: waits beside
    def certify(self, t, i_new):
        """A spare's wait beside its worker was checked only to H + check_tail_s when granted (a
        wait beside a relay drifts out of the V as the chain swings: it cannot be reserved for
        ever). Every tick a wait certified for less than cert_ahead_s beyond what is streamed is
        checked cert_step_s further on the track it has. If that fails the spare RETREATS; from
        above, a REJOIN brings it down again for a new handover time."""
        c = self.c
        step = int(float(c["cert_step_s"]) / self.g.dt)
        for j in self.jobs:
            if j["state"] not in ("out", "above"):
                continue
            n = j["spare"]
            if j["state"] == "above" and not j.get("recalling") and t >= j.get("next_try", 0.0):
                if not self.try_rejoin(j, t, i_new):
                    j["next_try"] = t + float(c["retry_s"])
            if j["cert_to"] >= self.i(self.ts[i_new] + float(c["cert_ahead_s"])):
                continue
            a = j["cert_to"]
            b = min(self.n, a + step)
            ok, why = self.chk.ok(n, self.R[n], a, b, flyable=False)
            if ok:
                j["cert_to"] = b
                continue
            if not j.get("cert_failing"):
                j["cert_failing"] = True
                self.metrics["cert_fail"] = self.metrics.get("cert_fail", 0) + 1
            if self.way_out(j, t, i_new, a, why):
                j["cert_failing"] = False
                continue
            # no way out THIS tick: the wait is still certified up to step a, so every tick until
            # then tries again. Only if the uncertified part is about to be streamed is the wait
            # really lost (R6's hole, design 7.2 item 1: must be 0)
            if a <= i_new + 2:
                self.metrics["cert_lost"] += 1
                self.chk.count("cert_lost", why)
                self.log(t, f"!! no certified wait for {n[-2:]} ({fmt(j['pos'])}): {why}; ways out: {j.get('out_why')}")
                j["cert_to"] = b

    def way_out(self, j, t, i_new, a, why):
        """A wait that cannot be certified further (from grid step a on). The ways out, in order:
        hand over NOW; RETREAT up to the OUT layer; give the job up and go HOME to a hold fix
        (the job is planned again with another spare)."""
        n, pos = j["spare"], j["pos"]
        step = int(float(self.c["cert_step_s"]) / self.g.dt)
        j["out_why"] = w = {}
        if j["state"] == "out":
            H_now = max(self.ts[i_new], j["arrive"] + self.sc.settle)
            if not j.get("recalling"):
                if self.i(H_now) < a and self.try_handover(j, t, i_new, H_now):
                    self.metrics["handover_now"] = self.metrics.get("handover_now", 0) + 1
                    return True
                w["handover"] = "too late" if self.i(H_now) >= a else "refused"
            b2 = min(self.n, i_new + 2 * step)
            if pos[0] == "relay":
                # T10-A10 (Review 1): the wait swings out of the V: stay at the work height but
                # held at the V's edge (moved toward the centre line). Still a wait beside.
                for mode in ("y", "x"):
                    cand = self.R[n].copy()
                    cand[i_new:, :2] = self.geo.pull_inside(cand[i_new:, :2], self.chk.fence_margin + float(self.c["retreat_inward_m"]), mode)
                    ok, why2 = self.chk.ok(n, cand, i_new, b2)
                    w["hold in " + mode] = why2
                    if ok:
                        self.commit(n, cand, i_new)
                        j.update(cert_to=b2)
                        self.metrics["holds_inward"] = self.metrics.get("holds_inward", 0) + 1
                        self.log(t, f"HOLD-IN {n[-2:]} ({fmt(pos)}) beside, held inside the V ({mode}): {why}")
                        return True
            # up to the OUT layer: straight up beside the worker, or (relay) up while held inside
            # the V; now, or a few seconds later while the wait is still certified (something
            # may be passing overhead)
            for delay in self.c["retreat_delays_s"]:
                i1 = i_new + int(round(float(delay) / self.g.dt))
                if delay and i1 >= a:
                    break
                for inward in ((None, "y", "x") if pos[0] == "relay" else (None,)):
                    cand = self.retreat_track(n, j, i1, inward)
                    ok, why2 = self.chk.ok(n, cand, i_new, max(b2, i1 + step))
                    w[f"retreat{' in ' + inward if inward else ''} +{delay:g}"] = why2
                    if ok:
                        self.commit(n, cand, i_new)
                        j.update(state="above", cert_to=max(b2, i1 + step), above_side=None)
                        self.metrics["retreats"] = self.metrics.get("retreats", 0) + 1
                        if inward:
                            self.metrics["retreats_inward"] = self.metrics.get("retreats_inward", 0) + 1
                        self.log(t, f"RETREAT {n[-2:]} ({fmt(pos)}) up to the OUT layer{' (held inside the V)' if inward else ''}{f' in {delay:g} s' if delay else ''}: {why}")
                        return True
        if j["state"] == "above" and abs(self.R[n][i_new, 2] - self.sc.out_alt) < 0.5:
            # T10-A11: something will cross its wait above: step aside at the OUT layer
            b2 = min(self.n, i_new + 2 * step)
            for side in [(sd, m) for m in ("y", "x") for sd in self.geo.side_options(pos)]:
                if side == j.get("above_side"):
                    continue
                cand = self.sidestep_track(n, j, side, i_new)
                ok, why2 = self.chk.ok(n, cand, i_new, b2)
                w[f"sidestep {side}"] = why2
                if ok:
                    self.commit(n, cand, i_new)
                    j.update(above_side=side, cert_to=b2)
                    self.metrics["sidesteps"] = self.metrics.get("sidesteps", 0) + 1
                    self.log(t, f"SIDESTEP {n[-2:]} ({fmt(pos)}) at the OUT layer to over side {side}: {why}")
                    return True
        for fix in self.free_fixes()[:int(self.c["options_per_tick"])]:
            try:
                cand, t_fix = self.out_home_track(n, self.ts[i_new], fix)
            except Exception as e:
                w["home"] = f"no ride: {e}"
                break
            if not self.repair(cand, i_new, self.i(t_fix) + 2):
                w["home"] = "jump"
                continue
            ok, why3 = self.chk.ok(n, cand, i_new, self.n)
            w["home"] = why3
            if ok:
                self.commit(n, cand, i_new)
                self.state[n] = "home"
                self.fix_of[n] = fix
                j.update(state="planned", spare=None, H0=None, last_why=None)
                self.metrics["job_aborts"] = self.metrics.get("job_aborts", 0) + 1
                self.log(t, f"ABORT {n[-2:]} ({fmt(pos)}) home to fix {fix}; the job is planned again: {why}")
                return True
        return False

    def try_rejoin(self, j, t, i_new):
        sc, c, n = self.sc, self.c, j["spare"]
        t1 = self.ts[i_new]
        p = self.R[n][i_new]
        if abs(p[2] - sc.out_alt) > 0.5 or np.hypot(*(p[:2] - self._above_xy(j)[i_new])) > 1.0:
            return False                              # not at its wait above yet
        dist = sc.relay_side_m if j["pos"][0] == "relay" else 0.0
        from mission.conductor.geometry import start_stop
        za = self.sp.ralt(j["pos"][1]) if j["pos"][0] == "relay" else sc.alt     # (T12-9)
        T = start_stop(dist, sc.slide_v, sc.slide_a) + (sc.out_alt - za) / sc.descent + sc.settle + sc.handover_s
        sides = [j["side"]] + [s for s in self.geo.side_options(j["pos"]) if s != j["side"]]
        for side in sides:
            for dh in c["h_shifts_s"]:
                H = t1 + T + dh
                cand = self.rejoin_track(n, j, side, i_new, H)
                i_b = min(self.n, self.i(H + float(c["check_tail_s"])))
                ok, why = self.chk.ok(n, cand, i_new, i_b)
                if ok:
                    self.commit(n, cand, i_new)
                    j.update(state="out", side=side, H=H, cert_to=i_b, arrive=H - sc.handover_s - sc.settle)
                    self.metrics["rejoins"] = self.metrics.get("rejoins", 0) + 1
                    self.log(t, f"REJOIN {n[-2:]} ({fmt(j['pos'])}) side {side} H {H:.0f}")
                    return True
                self.chk.count("rejoin", why)
        return False

    # ================================================================== RECALL (design 4.4)
    def recall(self, t, i_new):
        """Mission end. Spares that are out go home first, then the lanes east to west (they
        relay each other's radio: a lane can leave only from the far end), then the relays far
        to near. Each is a home track to a free hold fix, checked like any grant, radio
        included; a position whose handover is still under way is recalled after it."""
        if self.recall_q is None:
            for j in self.jobs:
                if j["state"] in ("planned", "prep"):
                    if j.get("spare"):
                        self.state[j["spare"]] = "ground"
                    j["state"] = "cancelled"
            # (T10-A12: a spare that is out keeps its job until its own RECALL is granted, so R6
            #  goes on certifying its wait; it just may not hand over any more)
            # T12-34 (end_finish_swaps): a spare that is already OUT for a drone that cannot last through
            # its own turn in the recall still relieves it: the fresh drone does the recall. Sending the
            # spare home at the mission end left 1-3 tired drones per seed in the air 40-310 s too long.
            keep = set()
            if self.c.get("end_finish_swaps", False):
                for j in self.jobs:
                    h = self.holder.get(j["pos"])
                    if j["state"] in ("out", "above") and h is not None and \
                            j["H"] <= t + float(self.c.get("end_finish_max_s", 1e9)) and \
                            self.takeoff[h] + self.sc.cap_s < self.need[j["pos"]]:
                        keep.add(j["num"])
            self._end_keep = keep
            outs = [j["spare"] for j in self.jobs if j["state"] in ("out", "above") and j["num"] not in keep]
            for j in self.jobs:
                if j["state"] in ("out", "above") and j["num"] not in keep:
                    j["recalling"] = True
            lanes = sorted((p for p in self.holder if p[0] == "surveyor"), key=lambda p: -p[1])
            relays = sorted((p for p in self.holder if p[0] == "relay"), key=lambda p: -p[1])
            self.recall_q = [("spare", n) for n in outs] + [("pos", p) for p in lanes + relays]
            self.recall_next = t
            self.log(t, f"MISSION END: recall of {len(self.recall_q)} drones begins")
        # (T12-34) a kept handover that has not happened end_finish_wait_s after the end is given up:
        # its spare goes home like the others
        for j in self.jobs:
            if j["num"] in getattr(self, "_end_keep", ()) and j["state"] in ("out", "above") and \
                    t >= self.t_end + float(self.c.get("end_finish_wait_s", 240.0)):
                self._end_keep.discard(j["num"])
                j["recalling"] = True
                self.recall_q.insert(0, ("spare", j["spare"]))
        if not self.recall_q or t < self.recall_next:
            return
        # T12-27: the spares that are out may go home in ANY order (nobody's radio hangs on them); the
        # places go east to west as before. One spare whose way home was refused stood at the head
        # of the list and stopped the whole recall for the rest of the run (seeds 4 and 8 of k31).
        if self.c.get("recall_convoy", False):
            if self._recall_convoy(t, i_new):
                return
            if getattr(self, "_convoy", None) != "done" and t <= self.t_end + float(self.c.get("recall_convoy_s", 30.0)):
                return                                # (nobody is recalled alone while the convoy may still go)
        heads = [q for q in self.recall_q if q[0] == "spare"] if self.c.get("recall_any_spare", False) else []
        first_pos = next((q for q in self.recall_q if q[0] == "pos"), None)
        cands = (heads + ([first_pos] if first_pos else [])) if heads else [self.recall_q[0]]
        granted = None
        for kind, x in cands[:4]:
            granted = self._recall_one(t, i_new, kind, x)
            if granted is not None:
                break
        if granted is None:
            return
        kind, x, n, fix = granted
        self.recall_q.remove((kind, x))
        self.recall_next = t + float(self.c["recall_gap_s"])
        self.metrics["grants_recall"] += 1
        self.log(t, f"RECALL {n[-2:]} ({fmt(x) if kind == 'pos' else 'spare out'}) to fix {fix}")

    def _recall_convoy(self, t, i_new):
        """T12-48: all lanes go home TOGETHER, one grant checked as a whole: the line shrinks onto the end
        points (conductor.end_points_from_gcs, west to east as the lanes are). Every drone flies
            (1 - f(t)) x its place on the line + f(t) x its end point,   f from 0 to 1, the same for all,
        and down to the HOME layer meanwhile. Neighbours only come from a lane spacing to the hold
        spacing, so the radio chain stays joined, and the westmost lane slides along the relay columns
        (they stand on the straight line from the GCS to it). One after the other the recall took 35 s
        per lane. Tried once a tick for recall_convoy_s, then one by one as before. True = granted."""
        c, sc = self.c, self.sc
        if getattr(self, "_convoy", None) == "done" or t > self.t_end + float(c.get("recall_convoy_s", 60.0)):
            return False
        lanes = sorted((p for k, p in self.recall_q if k == "pos" and p[0] == "surveyor" and p in self.holder), key=lambda p: p[1])
        # (the end points nobody holds or is on his way to)
        busy = [self.geo.fix_xy(k) for k in self.fix_of.values()]
        ends = [k for k in range(self.n_fixes, len(self.geo.fixes))
                if all(math.dist(self.geo.fix_xy(k), q) >= self.chk.sep_m for q in busy)]
        # everybody who still hangs on the lanes' radio goes with them: the spares that are out too
        self._convoy_try = getattr(self, "_convoy_try", -1) + 1
        x0 = min(self.geo.lane_xt[p[1]][i_new] for p in lanes) if lanes else 0.0
        outs = [x for k, x in self.recall_q if k == "spare" and self.state[x] in ("out", "above") and self.R[x][i_new][0] >= x0 - 10.0]
        outs = outs if self._convoy_try % 4 < 3 else []      # (spares west of the lanes have the relays' radio: recalled alone)
        who = [(self.holder[p], p) for p in lanes] + [(x, None) for x in outs]
        who.sort(key=lambda w: float(self.R[w[0]][i_new][0]))
        if len(lanes) < 3 or len(ends) < len(who):
            return False
        # (the west ones get the west points)
        ends = sorted(ends, key=lambda k: self.geo.fix_xy(k)[0])
        k = (self._convoy_try // 2) % (len(ends) - len(who) + 1)     # (a different run of end points every other try)
        ends = ends[k:k + len(who)]
        if any(j["pos"] in lanes and ((j["state"] == "done" and j["H_done"] + 30.0 > t) or
                                      (j["state"] in ("out", "above") and j["num"] in getattr(self, "_end_keep", ()))) for j in self.jobs):
            return False                              # (a handover is being flown, or its last one is still to come)
        ts, n_g = self.ts, self.n
        far = max(math.dist((float(self.R[n][i_new][0]), 0.0), self.geo.fix_xy(ends[r])) for r, (n, p) in enumerate(who))
        rate, T_acc = float(c.get("recall_convoy_mps", 10.0)) / far, 8.0     # (df/dt: west speed of the far lane; + the line's own 9.5)
        tau = np.clip(ts - ts[i_new], 0.0, None)
        T = 1.0 / rate + T_acc                        # speed up over T_acc, cruise, slow down over T_acc
        f = np.where(tau < T_acc, rate * tau ** 2 / (2 * T_acc),
                     np.where(tau < T - T_acc, rate * (tau - T_acc / 2), 1.0 - rate * np.clip(T - tau, 0.0, None) ** 2 / (2 * T_acc)))
        f = np.clip(f, 0.0, 1.0)
        cands = {}
        for r, (n, pos) in enumerate(who):
            e = np.array(self.geo.fix_xy(ends[r]), float)
            if pos is not None:
                P = self.geo.place(pos)
            else:
                # a spare: from where it is it moves with the line; what it was faster than the line fades in 4 s
                p0, dt = self.R[n][i_new], self.g.dt
                ly = np.asarray(self.sp.ly, float)
                v0 = (self.R[n][i_new + 1] - self.R[n][i_new]) / dt
                dv = np.array([v0[0], v0[1] - (ly[i_new + 1] - ly[i_new]) / dt])
                fade = np.where(tau < 4.0, tau - tau ** 2 / 8.0, 2.0)
                P = np.stack([p0[0] + dv[0] * fade, p0[1] + (ly - ly[i_new]) + dv[1] * fade], axis=1)
            z0 = float(self.R[n][i_new][2])
            z = np.maximum(sc.back_alt, z0 - sc.descent * tau) if sc.back_alt < z0 else np.minimum(sc.back_alt, z0 + sc.climb * tau)
            cand = self.R[n].copy()
            cand[i_new:, :2] = (1 - f[i_new:, None]) * P[i_new:, :2] + f[i_new:, None] * e
            cand[i_new:, 2] = z[i_new:]
            cands[n] = self.shape(n, cand)
        names = list(cands)
        for k, n in enumerate(names):                 # each against everyone (the others at their candidates); radio once
            also = {m: cands[m] for m in names if m != n}
            ok, why = self.chk.ok(n, cands[n], i_new, self.n, also=also, radio=(k == 0))
            if not ok:
                self.chk.count("recall", "convoy " + str(why))
                return False
        for r, (n, pos) in enumerate(who):
            self.commit(n, cands[n], i_new)
            self.fix_of[n] = ends[r]
            self.state[n] = "home"
            self.metrics["grants_recall"] += 1
            if pos is not None:
                self.holder.pop(pos)
                self.pos_of.pop(n, None)
                self.recall_q.remove(("pos", pos))
            else:
                self.recall_q.remove(("spare", n))
                for j in self.jobs:
                    if j.get("spare") == n and j["state"] in ("out", "above"):
                        j["state"] = "cancelled"
        self._convoy = "done"
        self.recall_next = t + float(c["recall_gap_s"])
        self.log(t, f"RECALL CONVOY: {len(lanes)} lanes and {len(outs)} spares leave together, home in {T:.0f} s")
        return True

    def _recall_one(self, t, i_new, kind, x):
        """One try to recall `x` (a spare that is out, or the drone of a place). Returns
        (kind, x, name, fix) when granted, None when not (refused, or nothing to do this tick)."""
        if kind == "spare" and self.state[x] in ("home", "descend", "ground", "lost"):
            self.recall_q.remove((kind, x))           # (R6 already sent it home: job given up)
            for j in self.jobs:
                if j["state"] in ("planned", "prep"):
                    j["state"] = "cancelled"
            return None
        if kind == "pos" and x not in self.holder:
            self.recall_q.remove((kind, x))           # (the place is empty: its drone was lost)
            return None
        if kind == "pos" and any(j["pos"] == x and j["state"] == "done" and j["H_done"] + 30.0 > t for j in self.jobs):
            return None                               # its handover is still under way
        if kind == "pos" and any(j["pos"] == x and j["state"] in ("out", "above") and j["num"] in getattr(self, "_end_keep", ())
                                 and t < self.t_end + float(self.c.get("end_finish_wait_s", 240.0)) for j in self.jobs):
            return None                               # (T12-34) its last handover is still to come
        fixes = self.free_fixes()
        if not fixes:
            self.metrics["refused_recall"] += 1
            self.chk.count("recall", "nofix")
            return None
        H = self.ts[i_new]
        n = x if kind == "spare" else self.holder[x]
        ok, why, cand, fix = False, "nofix", None, None
        for fix in fixes[:int(self.c["options_per_tick"])]:
            try:
                cand, t_fix = self.out_home_track(n, H, fix) if kind == "spare" else self.home_track(n, x, H, fix)
            except Exception as e:                    # (T9's rider found no way home from here yet)
                ok, why = False, f"noride {e}"
                continue
            ok, why = (self.chk.ok(n, cand, i_new, self.n)
                       if self.repair(cand, i_new, self.i(t_fix) + 2) else (False, "fly jump"))
            if ok:
                break
        if not ok:
            self.metrics["refused_recall"] += 1
            self.chk.count("recall", why)
            return None
        self.commit(n, cand, i_new)
        self.fix_of[n] = fix
        self.state[n] = "home"
        if kind == "pos":
            self.holder.pop(x)
            self.pos_of.pop(n, None)
        else:
            for j in self.jobs:
                if j.get("spare") == n and j["state"] in ("out", "above"):
                    j["state"] = "cancelled"
        return kind, x, n, fix


def fmt(p):
    return ("R" if p[0] == "relay" else "S") + str(p[1])
