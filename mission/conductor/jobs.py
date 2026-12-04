"""
jobs.py - the conductor's STRATEGIC layer (design 4.0): which position is handed over, when.

Nothing here moves a drone. Every tick:
  1. every position whose present holder cannot last to the end of the mission gets a JOB, with
     that holder's DEADLINE (take-off + battery cap - worst trip home - reserve);
  2. the handover times of the jobs not started yet are re-planned BACKWARDS from the deadlines:
     as late as deadline - slack_s, at least gap_s apart, never after the mission end -
     end_margin_s (D63), and never earlier than a spare could get there from now.

A job is a dict:
    pos        (kind, index)             num       its number (order of creation)
    deadline   sim s                     H         planned handover time (re-planned until its LIFT)
    state      planned -> prep (a spare is arming) -> out (LIFT granted, spare on its way / beside)
               -> done (HANDOVER granted) | above (R6: retreated, waiting to REJOIN) | cancelled
    spare, side, lift, cert_to, ...      filled in by the grants
"""
import math

OPEN = ("planned", "prep", "out", "above")


class Jobs:
    """Mixed into the Conductor (uses its sp, sc, c, holder, takeoff, t_end, jobs)."""

    def deadline(self, name, pos):
        """The latest handover time for `name` working at `pos` (battery)."""
        return self.takeoff[name] + self.sc.cap_s - self.sp.home_time(*pos) - self.sc.reserve_s

    def lead(self, pos):
        """How long before the handover a spare for `pos` must lift (s; found once per position
        with T9's builders: the smallest lead whose flight arrives 10 s before the handover)."""
        if pos not in self._lead:
            n = next(iter(self.pad))                      # any drone's pad (the leads differ by ~1 s)
            side = self.geo.side_options(pos)[0]
            best = None
            for L in range(60, 400, 5):
                if all(self.spare_track(n, pos, side, H - L, H, pad=self.geo.spawn_pad[n])[1] <= H - 10
                       for H in (self.t_start + 570.0, self.t_start + 596.0)):
                    best = L
                    break
            self._lead[pos] = float(best or 300)
        return self._lead[pos]

    # ---- T12-15: the trip out depends on WHEN the spare lifts (it must meet the moving line)
    def out_table(self, pos):
        """How long a spare for `pos` takes from lift to "arrived" for every lift phase of the
        line's back-and-forth (period 2 x pass_s), in steps of lead_phase_step_s. In the 1 km
        world this is a sawtooth: 146 to 325 s for lane 9. Built once per position."""
        if pos not in self._out_tab:
            step = float(self.c.get("lead_phase_step_s", 5.0))
            period = 2.0 * self.sp.pass_s
            t_ref = self.t_start + 2.0 * period
            n = next(iter(self.pad))
            side = self.geo.side_options(pos)[0]
            tab = []
            for k in range(int(math.ceil(period / step))):
                tl = t_ref + k * step
                try:
                    arr = self.spare_track(n, pos, side, tl, tl + 600.0, pad=self.geo.spawn_pad[n])[1]
                except Exception:
                    arr = math.inf
                tab.append(arr - tl if math.isfinite(arr) else 600.0)
            self._out_tab[pos] = (t_ref, step, period, tab)
        return self._out_tab[pos]

    def out_time(self, pos, t_lift):
        """The trip out (s) for a lift at t_lift (the worse of the two table steps around it)."""
        t_ref, step, period, tab = self.out_table(pos)
        k = ((t_lift - t_ref) % period) / step
        a, b = int(math.floor(k)) % len(tab), int(math.ceil(k)) % len(tab)
        if abs(tab[a] - tab[b]) <= 2.0 * step:
            return tab[a] + (tab[b] - tab[a]) * (k - math.floor(k))    # (the same arrival: in between)
        return max(tab[a], tab[b])                                    # (across a jump: the worse)

    def lead_for(self, pos, H):
        """The SHORTEST lead for a handover at H: the latest lift whose trip still arrives
        lead_spare_s before H (T12-15). Without conductor.lead_by_phase: the one worst-case lead."""
        if not self.c.get("lead_by_phase", False):
            return self.lead(pos)
        spare = float(self.c.get("lead_spare_s", 15.0))
        for L in range(40, 420, 5):
            if self.out_time(pos, H - L) + spare <= L:
                return float(L)
        return self.lead(pos)

    def lead_min(self, pos):
        """The shortest lead any handover time can have (for "could a spare still get there?")."""
        if not self.c.get("lead_by_phase", False):
            return self.lead(pos)
        return min(self.out_table(pos)[3]) + float(self.c.get("lead_spare_s", 15.0))

    def lift_is_timely(self, pos, t_lift):
        """T12-15: is lifting NOW as good as waiting? False when a lift up to lift_wait_max_s later
        would arrive at least lift_wait_gain_s EARLIER than this one (the spare would only hang in
        the air waiting for the line: battery spent, and the way out blocked for the next spare)."""
        if not self.c.get("lead_by_phase", False):
            return True
        now = t_lift + self.out_time(pos, t_lift)
        step = self.out_table(pos)[1]
        best = min(t_lift + d * step + self.out_time(pos, t_lift + d * step)
                   for d in range(1, int(float(self.c.get("lift_wait_max_s", 60.0)) / step) + 1))
        return now <= best + float(self.c.get("lift_wait_gain_s", 20.0))

    # ---- T12-18: the swap timetable (conductor.timetable): handovers on the line's own rhythm
    def home_table(self, pos):
        """The trip home (s, handover -> landed on the farthest pad) for every handover phase of
        the line's back-and-forth, in steps of 4 s (T9's own home tracks; sp.home_time is the
        worst of these)."""
        if pos not in self._home_tab:
            sp, step = self.sp, 4.0
            period = 2.0 * sp.pass_s
            t_ref = self.t_start + 2.0 * period
            far_pad = min(sp.pads_all, key=lambda p: p[0])
            tab = []
            for k in range(int(math.ceil(period / step))):
                H = t_ref + k * step
                try:
                    if pos[0] == "surveyor":
                        _tr, info = sp.tired_surveyor_track("x", pos[1], H, far_pad)
                    else:
                        _tr, info = sp.tired_relay_track("x", pos[1], H, far_pad, H + 10.0)
                    tab.append(info["land_t"] - H)
                except Exception:
                    tab.append(sp.home_time(*pos))
            self._home_tab[pos] = (t_ref, step, period, tab)
        return self._home_tab[pos]

    def home_at(self, pos, H):
        """The trip home for a handover at H (the worst of the table steps around it, + 1 step)."""
        t_ref, step, period, tab = self.home_table(pos)
        k = int(math.floor(((H - t_ref) % period) / step))
        return max(tab[(k - 1) % len(tab)], tab[k % len(tab)], tab[(k + 1) % len(tab)])

    def slots(self, pos):
        """The moments in the line's rhythm at which a spare for `pos` ARRIVES when it lifts just
        in time (the trip out meets the moving line only at certain moments: a lift 5 s later
        arrives at the same time, until the next moment). Returns (t_ref, period, [phases]) with
        the handover phase = arrival + lead_spare_s; [] when the arrivals are spread all over
        the rhythm (a relay near the GCS: any time is as good)."""
        if pos not in self._slots:
            t_ref, step, period, tab = self.out_table(pos)
            arr = sorted(((k * step + o) % period) for k, o in enumerate(tab) if o < 599.0)
            groups = []
            for a in arr:
                if groups and a - groups[-1][-1] <= 6.0:
                    groups[-1].append(a)
                else:
                    groups.append([a])
            # (a group stretched over more than 30 s is no "moment": arrivals at any time, no slots)
            ph = [(g[-1] + float(self.c.get("lead_spare_s", 15.0))) % period for g in groups
                  if len(g) >= 3 and g[-1] - g[0] <= 30.0]
            spread = any(g[-1] - g[0] > 30.0 for g in groups)
            self._slots[pos] = (t_ref, period, sorted(ph) if (0 < len(ph) <= 6 and not spread) else [])
        return self._slots[pos]

    def slot_at_or_before(self, pos, t_max):
        t_ref, period, ph = self.slots(pos)
        if not ph:
            return t_max
        n = math.floor((t_max - t_ref) / period)
        return max(t for t in (t_ref + (n + d) * period + p for d in (-1, 0) for p in ph) if t <= t_max + 1e-6)

    def slot_at_or_after(self, pos, t_min):
        t_ref, period, ph = self.slots(pos)
        if not ph:
            return t_min
        n = math.floor((t_min - t_ref) / period)
        return min(t for t in (t_ref + (n + d) * period + p for d in (0, 1) for p in ph) if t >= t_min - 1e-6)

    def deadline_tt(self, name, pos):
        """T12-18: the latest handover for `name` at `pos` by its REAL trip home from that moment
        (not the worst trip of the whole rhythm): the latest slot H with H + home(H) inside the battery."""
        limit = self.takeoff[name] + self.sc.cap_s - self.sc.reserve_s
        t_ref, step, period, tab = self.home_table(pos)
        H = self.slot_at_or_before(pos, limit - min(tab))
        for _ in range(40):
            if H + self.home_at(pos, H) <= limit:
                return H
            H = self.slot_at_or_before(pos, H - 2.0)
        return self.deadline(name, pos)

    def plan_vacant(self, t):
        """T12 Review 2 item 4: a place whose drone was lost gets ONE job, due now: one spare is
        sent to the gap (a job already under way for that place simply goes on and fills it)."""
        if getattr(self, "launching", False) and not getattr(self, "_launch_planned", False):
            # T12-36: the launch: one job per place, in the order the radio needs (relays near to far,
            # then lanes west to east), their take-overs launch_gap_s apart. Their times stay fixed.
            self._launch_planned = True
            order = sorted((p for p in self.vacant if p[0] == "relay"), key=lambda p: p[1]) + \
                sorted((p for p in self.vacant if p[0] == "surveyor"), key=lambda p: p[1])
            gap = float(self.c.get("launch_gap_s", 20.0))
            H = t
            for pos in order:
                H = max(H + gap, t + self.lead_min(pos) + float(self.c["prep_lead_s"]))
                self.jobs.append(dict(pos=pos, H=H, H0=H, deadline=H, state="planned", vacant=True, launch=True,
                                      num=len(self.jobs) + 1, refusals={}))
        for pos in list(self.vacant):
            if any(j["pos"] == pos and j["state"] in OPEN for j in self.jobs):
                continue
            H = t + self.lead_min(pos) + float(self.c["prep_lead_s"])
            self.jobs.append(dict(pos=pos, H=H, H0=None, deadline=t, state="planned", vacant=True,
                                  num=len(self.jobs) + 1, refusals={}))

    def plan_jobs(self, t):
        self._now = t
        c, sc = self.c, self.sc
        slack, gap = float(c["slack_s"]), float(c["gap_s"])
        self.plan_vacant(t)
        if c.get("timetable", False):
            return self.plan_jobs_tt(t)
        # 1. new jobs
        for pos in list(self.holder):
            if any(j["pos"] == pos and j["state"] in OPEN for j in self.jobs):
                continue
            h = self.holder[pos]
            if self.takeoff[h] + sc.cap_s >= self.need[pos]:
                continue                                  # this holder lasts to the end
            dl = self.deadline(h, pos)
            self.jobs.append(dict(pos=pos, H=dl - slack, H0=None, deadline=dl, state="planned",
                                  num=len(self.jobs) + 1, refusals={}))
        # 2. re-plan the handover times of the jobs not started yet, latest deadline first
        planned = sorted((j for j in self.jobs if j["state"] == "planned" and not j.get("launch")), key=lambda j: -j["deadline"])
        fixed = sorted(j["H"] for j in self.jobs if j["state"] in ("prep", "out", "above"))
        nxt = math.inf
        for j in planned:
            H = min(j["deadline"] - slack, nxt - gap, self.t_end - float(c["end_margin_s"]))
            for fH in fixed:                              # keep gap_s from the handovers under way
                if abs(H - fH) < gap:
                    H = min(H, fH - gap)
            earliest = t + self.lead_min(j["pos"]) + float(c["prep_lead_s"])
            j["H"] = max(H, earliest)
            if j["H0"] is None:
                j["H0"] = j["H"]
            nxt = j["H"]

    def plan_jobs_tt(self, t):
        """T12-18: plan_jobs on the timetable. Each job's deadline is the latest SLOT its tired
        drone's battery allows (deadline_tt); its handover is the latest slot at least slack_s
        before that, gap_s from the others, and never earlier than a spare can get there."""
        c, sc = self.c, self.sc
        slack, gap = float(c["slack_s"]), float(c["gap_s"])
        for pos in list(self.holder):
            if any(j["pos"] == pos and j["state"] in OPEN for j in self.jobs):
                continue
            h = self.holder[pos]
            if self.takeoff[h] + sc.cap_s >= self.need[pos]:
                continue                                  # this holder lasts to the end
            dl = self.deadline_tt(h, pos)
            self.jobs.append(dict(pos=pos, H=self.slot_at_or_before(pos, dl - slack), H0=None, deadline=dl,
                                  state="planned", num=len(self.jobs) + 1, refusals={}))
        # The lanes share their slots (the spares all meet the line at the same moments of its
        # sweep), so "gap_s apart" cannot hold between lanes. Instead: at most tt_per_moment
        # handovers within tt_moment_s of each other; a job that finds its moment full takes the
        # slot before. That spreads the first round (every first drone took off within two
        # minutes, and there are fewer spares than places) back toward START, so the drones
        # relieved first are home and ready again for the last of that round.
        planned = sorted((j for j in self.jobs if j["state"] == "planned" and not j.get("launch")), key=lambda j: -j["deadline"])
        if c.get("tt_far_first", False):
            # T12-25: the latest moments go to the places whose spare has the SHORTEST trip out, the
            # earlier ones to the far lanes. In the first round every deadline falls within two
            # minutes and there are fewer spares than places: the far lanes, planned last, found no
            # spare left (their spares must lift 150 s ahead, before the first relieved drones are
            # back), while a relay's spare lifts 50 s ahead and can be one of those.
            planned.sort(key=lambda j: -(j["deadline"] - self.lead_min(j["pos"])))
        taken = [j["H"] for j in self.jobs if j["state"] in ("prep", "out", "above")]
        per, win = int(c.get("tt_per_moment", 2)), float(c.get("tt_moment_s", 20.0))
        for j in planned:
            pos = j["pos"]
            earliest = t + self.lead_min(pos) + float(c["prep_lead_s"])
            H = self.slot_at_or_before(pos, min(j["deadline"] - slack, self.t_end - float(c["end_margin_s"])))
            full = lambda h: sum(1 for a in taken if abs(a - h) < win) >= per
            for _ in range(12):
                if not full(H):
                    break
                Hb = self.slot_at_or_before(pos, H - win)
                if Hb < earliest:
                    break
                H = Hb
            if H < earliest:
                H = self.slot_at_or_after(pos, earliest)
            if c.get("tt_overflow_later", False):
                # T12-31: a job with no free moment before its own takes the next free one AFTER, not a
                # full one (in the first round five far lanes piled onto the first moment after START;
                # two got away, the other three were refused for 400-500 s)
                for _ in range(12):
                    if not full(H):
                        break
                    H = self.slot_at_or_after(pos, H + win)
            j["H"] = H
            taken.append(H)
            if j["H0"] is None:
                j["H0"] = j["H"]

    def next_planned(self):
        """The planned job with the earliest handover (the only one that may take a spare)."""
        planned = [j for j in self.jobs if j["state"] == "planned"]
        launch = [j for j in planned if j.get("launch")]
        if launch:
            # T12-36: the launch goes strictly in its order: the next place's spare is armed only once
            # the one before it has been granted its lift (else a later relay went up first, could not
            # take its place for want of the chain behind it, and stood in everyone's way)
            # (T12-46: an EARLIER place that lost its lift goes before one that waits for it)
            first = min(launch, key=lambda j: j["num"])
            ahead = self.c.get("launch_arm_ahead", False)
            if (not ahead and any(j.get("launch") and j["state"] == "prep" and j["num"] < first["num"] for j in self.jobs)) or \
                    sum(1 for j in self.jobs if j.get("launch") and j["state"] == "prep") >= 2:
                return None
            # T12-51 (launch_arm_ahead): the next place's spare is armed while the one before it still
            # waits for its lift (at most 2 armed), so it is READY the moment its turn comes: one at a
            # time, every launch lift waited about 19 s for its spare to arm after the one before it
            # (17 places, about 300 s of the 550 s launch). The lifts themselves stay in order (grant_lifts).
            if any(j.get("launch") and j["state"] == "prep" for j in self.jobs) and not first.get("spare_lost") \
                    and not ahead:
                return None
            return first
        if planned and self.c.get("overdue_first", False):
            # T12-26: a job that can no longer meet its deadline (even a spare lifting now arrives
            # after it) has first call on the next free spare, the longest overdue first. By the
            # earliest handover time alone such a job was never chosen: its earliest possible
            # handover is always a whole trip away, and some other job is always due sooner (the
            # east lane's first drone flew the whole mission, 1,000 s over, in batch k30).
            now = getattr(self, "_now", None)
            if now is not None:
                over = [j for j in planned if now + self.lead_min(j["pos"]) > j["deadline"]]
                if over:
                    return min(over, key=lambda j: (j["deadline"], j["num"]))
        if planned and self.c.get("next_by_lift_deadline", False):
            # T12-24: the job whose spare must LIFT soonest (its deadline less its trip out). By the
            # handover time alone an overdue far-lane job never got a spare: its earliest possible
            # handover is always 160 s away, and some nearer job is always due before that
            # (two far lanes waited 600 s and more per seed).
            return min(planned, key=lambda j: (j["deadline"] - self.lead_min(j["pos"]), j["num"]))
        return min(planned, key=lambda j: j["H"]) if planned else None
