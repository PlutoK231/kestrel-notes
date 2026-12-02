"""
t10_conductor_proto.py - the Manager's working prototype of the T10 CONDUCTOR (1 Dec).

What it is
    One live planner at the GCS (the "conductor") owns the future of every drone as a
    time-indexed 3D track (a position for every 0.5 s of sim time). Every second it streams to
    every airborne drone the next SNIP_S seconds of that drone's own track. A drone flies that
    stream (position + velocity + acceleration feed-forward) and nothing else.
    Nothing that was already streamed is ever changed (the COMMIT RULE). Every change of plan is
    a GRANT that takes effect SNIP_S seconds in the future, and is given only if the drone's whole
    new future (to the end of the mission, every track ends in a hold) keeps R_SAFE + margin from
    every other drone's committed future, stays in the fence, keeps everyone in radio, and does
    not clash on the pads. If a grant is refused the drone simply keeps flying what it has
    (which is always safe: it was checked when it was granted) and asks again next second.
    The grants: LIFT (pad -> beside its worker), HANDOVER (tired up and home to a hold fix, spare
    into the place), DESCENT (hold fix -> pad, guided down, LAND) and RECALL (a worker home at the
    mission end); plus R6's re-certification of waits beside (RETREAT / REJOIN). The strategic
    layer (live_jobs) re-plans every tick which position is handed over when.

Why
    T9 and T9X: plans that pass verify() fly 0/12 because ~50 local run-time rules (holds,
    yields, queues, claims, column checks, leash...) each move a drone off its plan, nobody
    re-plans, and the rules deadlock each other. Here there are no local rules: the drones
    are told where to be, every second, by one authority that checks before it commits.

How this prototype is built
    It imports the T9 branch's own geometry and flight builders (mission/swap_plan.py,
    mission/swaps.py: the line, the relay chain, the beside points, the out-ride and the
    home-ride laws, the corridor legs), so the shapes of the flights are T9's. What is new is
    the conductor around them. The realised flight of every drone is the T6c fake autopilot
    (mission/tools/fake_autopilot.py) flying the streamed points at 10 Hz, with radio loss
    and latency. All checks at the end are on those REALISED positions.

Run (from a checkout of task/T9, or with --repo pointing at one; needs vec_ap.py next to it):
    python docs/plans/t10_conductor_proto.py --seed 1 --fast        # logic only, ~1 min
    python docs/plans/t10_conductor_proto.py --seed 1               # + fake autopilot flying the streams
    python docs/plans/t10_conductor_proto.py --seed 1 --fast -v --set SLACK_S=180 'DESIGN_SET=[]'
Prints one JSON line of metrics (checks on the realised positions; --fast: on the committed tracks).
Defaults = the best configuration found on 1 Dec (design T10_CONDUCTOR.md section 7).
"""
import argparse
import json
import math
import os
import random
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# ------------------------------------------------------------------ settings (one place)
S = dict(
    SNIP_S=6.0,          # each stream carries this many seconds of the drone's track (commit horizon)
    TICK_S=1.0,          # the conductor runs once per sim second
    MARGIN_M=4.0,        # grants keep R_SAFE + this (= d56 sep_margin_m; covers tracking error)
    HOP_M=95.0,          # radio hop limit used by the grants and the check (D50 chain rule)
    PREP_LEAD_S=14.0,    # a spare is told to prepare (arm, GUIDED) this long before its planned lift
    PREP_S=(8.0, 16.0),  # ... and is ready after a random time in this range (disturbance)
    LAND_S=(12.0, 20.0), # LAND from land_from_m to touchdown takes this long (random; reserved at the max)
    LOSS=0.02,           # chance that one stream message is lost (2 %: BER 1e-5 on 200 B is 1.6 %)
    LAT_S=(0.02, 0.25),  # stream latency (5 ms per hop + retries)
    CTRL_HZ=10.0,        # the drone's follower rate
    START_AT=330.0,      # the prototype starts here with the formation on its places (see notes)
    LIFT_PATIENCE_S=240.0,  # a job whose spare cannot lift for this long is re-planned later
    FIXES=[(-335.0, -15.0), (-335.0, 15.0), (-305.0, -30.0), (-305.0, 0.0), (-305.0, 30.0),
           (-275.0, -45.0), (-275.0, -15.0), (-275.0, 15.0), (-275.0, 45.0)],   # hold fixes at the HOME layer
    G_S=48.0,            # EDF job mode: one handover at most every G s
    CHECK_TAIL_S=20.0,   # a LIFT is checked until this long after its planned handover (the beside wait
                         # beyond that is re-checked every tick by the WATCH, not reserved for ever)
    H_SHIFTS=[0, 12, 24, 48, 96],   # a LIFT may move its handover later by one of these
    RETRY_S=3.0,         # a refused LIFT asks again after this long
    WATCH_S=120.0,       # every tick: all committed tracks checked pairwise this far ahead
    RIDE_SLACK_S=0.0,    # T9-111's 20 s wait at the corridor exit is for open-loop lateness: not needed here
    RIDE_OPTS=[[0, 0], [30, 30]],   # surveyor spares: (lock_dx, wait_back) options of T9-166/168
    DIRECT_HOME=False,   # (tried: a HANDOVER first sends the tired drone straight home to a pad; it books the apron
                         #  minutes ahead and blocks the lifts - worse)
    DIRECT_PADS=4,
    EXTRA_LEAD_S=0.0,    # launch this much earlier than the ride needs (slack for refused lifts)
    SLACK_S=220.0,        # live jobs: plan each handover this long before its tired drone's deadline
    END_MARGIN_S=60.0,
    EARLY_DOWN=True,
    JOB_AT_LIFT=False,   # (tried: the LIFT grant reserves the whole job, tired drone included; safe but only
                         #  15-16 of 23 handovers happened - too restrictive. Default: R6 certify/retreat)
    JOB_FIXES=3,         # ... trying at most this many free hold fixes    # the LIFT grant reserves the whole job (spare in, tired drone home to a fix)     # lane spares come down beside as soon as they arrive (not at the OUT layer until H)   # live jobs: the last handovers are planned at least this long before the mission end
    DESIGN_SET=["geofence.v.edge_half_width_m=100"],   # D55: the owner allows the V at +-100 m (80 m: relays' waits drift out)
    CERT_AHEAD_S=25.0,   # R6: a beside wait must stay certified at least this far beyond the streamed part ...
                         # (T10-P-2 tried 45 s: fewer handovers (29-33 vs 33-37 of 8 seeds), more sorties over; dropped)
    CERT_STEP_S=20.0,    # ... extended this much at a time
    # T10 part B0 item 2 (D71, owner's idea; design 7.2b): the relay layout.
    #   chain   = D50's chain of 4 relays from the GCS to surveyor 0 (bends with the line);
    #   columns = 3 relays on fixed x, moving only north-south at y = f x the line's y.
    RELAYS="chain",
    # Manager's numbers were [[-285, 0.20], [-255, 0.35], [-195, 0.65]] (hop 92.2, pair 26.4): but at
    # y = 0 the relay at x = -195 sits 1.3 m from lane 0's east beside point and lane 1's west one, and
    # the relay at -255 6 m from lane 0's west one, so lane 0 has no beside point twice a pass
    # (T10-P-4). These keep every limit AND free lane 0's east side (53 m) and both of lane 1's
    # (probe colgeo/colsearch: longest hop 86.0 m, closest pair 25.6 m, fence margin 3.5 m, V +-100).
    COLUMNS=[[-310.0, 0.15], [-278.0, 0.30], [-247.0, 0.65]],
    RECALL_BUDGET=40,    # T10-P-3: recall candidates tried per tick (all drones still out, in order) ...
    RECALL_PADS=2,       # ... each first straight home to one of this many free pads ...
    RECALL_FIXES=2,      # ... then to this many free fixes. (T10-P-8b: with 4 + 9 per drone and a budget of
                         #  12 only the FIRST drone was ever tried; first = a lane that was another's radio
                         #  link -> refused for ever -> missions never ended, 8 of 8 seeds)
    RECALL_BY_BATTERY=True,   # T10-P-8: recall order = oldest take-off first (was: spares, lanes east first, relays)
    ESCAPE_HOME=True,    # T10-P-2: a wait that can be neither extended nor retreated goes home to a free fix ...
    ESCAPE_LAST_S=8.0,   # ... only in the last seconds of its certified part (it costs the job)
    # T10-P-1 (L9): every candidate track is made flyable before it is checked (Conductor.fly)
    SHAPE=True,
    SHAPE_V=10.0,        # horizontal speed limit (m/s; the 10 m/s rule; a slide beside the moving line needs 9.8)
    SHAPE_A=2.5,         # horizontal acceleration limit (m/s2; the builders' accel_mps2; autopilot 4.3 / 5.3)
    SHAPE_A_OK=4.0,      # ... a builder's track is re-shaped only where it needs more than this (autopilot 4.3)
    SHAPE_CLIMB=5.0,     # climb (m/s; D64), the fake autopilot does 6.1
    SHAPE_DESCENT=5.0,   # guided descent (m/s; recall_descent_mps), the fake autopilot does 8.7
    SHAPE_AZ=2.0,        # vertical acceleration (m/s2), the fake autopilot does 2.5
)


def load_repo(repo):
    sys.path.insert(0, repo)
    from mission.tools.t9_design import build
    data = json.load(open(os.path.join(repo, "runs/swap_plans/design/d56.json")))
    design = dict(data["design"], set=list(data["design"].get("set") or []) + list(S.get("DESIGN_SET", [])))
    sp, spares, cfg, params, man, base = build(design)
    return sp, spares, cfg, params, man, data


class Conductor:
    def __init__(self, repo, seed=1, jobs_mode="d56", verbose=False):
        sp, spares, cfg, params, man, data = load_repo(repo)
        from mission.swap_plan import leg_xy, vertical_z
        from mission.mission_plan import start_stop_time, start_stop_distance
        self.leg_xy, self.vertical_z = leg_xy, vertical_z
        self.sst, self.ssd = start_stop_time, start_stop_distance
        self.sp, self.sc, self.g, self.plan = sp, sp.sc, sp.grid, sp.plan
        self.cfg, self.params = cfg, params
        sp.sc.ride_slack_s = float(S["RIDE_SLACK_S"])
        self.rng = random.Random(seed)
        self.v = verbose
        g, sc = self.g, self.sc
        self.n = g.n
        self.ts = g.times(0, g.n)
        self.rsafe = float(params["R_SAFE"])
        self.lim = self.rsafe + S["MARGIN_M"]
        self.gcs = np.array(self.plan.gcs_xyz, float)
        self.t_start, self.t_end = sp.t0, sp.end_t
        # --- the places (where the working drone of each position is, every grid step)
        self.roles = dict(self.plan.roles)
        self.extra_spares = []
        if S["RELAYS"] == "columns":
            self.columns()
        self.places = {}
        ly = sp.ly
        for lane, x in sorted(self.plan.lane_x.items()):
            a = np.zeros((g.n, 3)); a[:, 0] = x; a[:, 1] = ly; a[:, 2] = sc.alt
            self.places[("surveyor", lane)] = a
        keys = sorted(sp.roster["relay"])
        for j, k in enumerate(keys):
            a = np.zeros((g.n, 3)); a[:, :2] = sp.rel[len(keys)][:, j]; a[:, 2] = sc.alt
            self.places[("relay", k)] = a
        self._beside = {}
        # T10-P-1: the places (and beside points) are ACCEPTED references for fly(): the D50
        # chain's relay places need up to 11 m/s2 for a moment at the line's turns, but the
        # autopilot follows them within ~3 m (p99.9, fake-autopilot runs), and they must stay
        # exactly as D50 spaces them (shaping them broke relay 3 vs lane 0's 24 m). fly()
        # re-shapes only the builders' stitches, never a part of a track that IS a place.
        self._refs = list(self.places.values())
        # --- the drones
        self.pads = {v["name"]: tuple(float(c) for c in v["spawn"]["enu"][:2]) for v in man["vehicles"]}
        self.all_pads = sorted(set(self.pads.values()))     # the kit's 24 pads (fixed)
        self.R = {}                      # committed track of every drone (n, 3)
        self.sent = {}                   # last grid index streamed to each drone (commit boundary)
        self.state, self.holder, self.takeoff, self.ready_t = {}, {}, {}, {}
        self.pos_of = {}
        self.sorties = {n: [] for n in self.pads}      # [take-off, landing] of every flight
        for n, (k, p) in self.roles.items():
            self.R[n] = self.places[(k, p)].copy()
            self.state[n] = "work"
            self.holder[(k, p)] = n
            self.pos_of[n] = (k, p)
            self.takeoff[n] = float(base_takeoff(data, n))
            self.sorties[n].append([self.takeoff[n], None])     # the formation flight (took off before START)
        self.spares = [n for n in spares] + self.extra_spares
        for n in self.spares:
            self.R[n] = self._ground(n)
            self.state[n] = "ground"
            self.ready_t[n] = 0.0
        self.names = sorted(self.R)
        self.i_now = g.i(S["START_AT"])
        for n in self.names:
            self.sent[n] = self.i_now
        self.ops = []                    # pad low windows (pad, t_from, t_to, name)
        self.fix_of = {}                 # name -> hold fix index
        self.metrics = dict(grants_lift=0, grants_handover=0, grants_descent=0, grants_recall=0,
                            refused_lift=0, refused_handover=0, refused_descent=0, refused_recall=0,
                            commit_violations=0, jobs_late=0, tick_ms_max=0.0, tick_ms_mean=0.0)
        self.why = {}
        self.events = []
        # --- the strategic layer: the job list
        self.jobs_mode = jobs_mode
        self.need = sp.end_need()
        if jobs_mode == "d56":
            rows = data["design"]["rows"]
            self.jobs = [dict(pos=pos_of(r[0]), H=float(r[1]), num=i + 1) for i, r in enumerate(rows)]
        elif jobs_mode == "live":
            self.jobs = []
            self.live_jobs(S["START_AT"])
        else:
            self.jobs = self.edf_jobs()
        self.jobs.sort(key=lambda j: j["H"])
        for j in self.jobs:
            j.setdefault("state", "planned")
            if j.get("H0") is None:
                j["H0"] = j["H"]

    def columns(self):
        """T10 B0 item 2: column relays. The relays keep T9's keys 0.. (0 nearest the GCS); the
        last one of the chain is not needed (its drone starts on its pad as a spare), and the
        rest get fixed-x columns: relay k at (COLUMNS[k][0], COLUMNS[k][1] x the line's y). T9's
        builders read every relay position from sp.rel[n] (relay_place, relay_side_xy), so the
        spare and tired-relay tracks follow the columns with no other change."""
        sp, g = self.sp, self.g
        cols = S["COLUMNS"]
        keys = sorted(sp.roster["relay"])
        drop = keys[len(cols):]
        for k in drop:
            name = sp.roster["relay"].pop(k)
            self.roles.pop(name)
            self.extra_spares.append(name)
        arr = np.zeros((g.n, len(cols), 2))
        for k, (x, f) in enumerate(cols):
            arr[:, k, 0] = x
            arr[:, k, 1] = f * sp.ly
        sp.rel[len(cols)] = arr
        sp.home_s.clear()
        sp._core_cache.clear()
        sp._ride_cache.clear()

    # ------------------------------------------------------------------ small helpers
    def i(self, t):
        return max(0, min(self.n - 1, self.g.i(t)))

    def _ground(self, n, pad=None):
        p = pad or self.pads[n]
        a = np.zeros((self.n, 3)); a[:, 0] = p[0]; a[:, 1] = p[1]
        return a

    def beside(self, pos, side):
        """The beside point of a position for side option `side` (lane: +-1 = east / west half a
        lane; relay: (sign, deg) as T9's relay_side_xy)."""
        key = (pos, side)
        if key not in self._beside:
            sp, sc = self.sp, self.sc
            a = self.places[pos].copy()
            if pos[0] == "surveyor":
                a[:, 0] = self.places[pos][:, 0] + side * self.lane_side(pos[1])
            else:
                sign, deg = side
                for i in range(self.n):
                    a[i, :2] = sp.relay_side_xy(i, pos[1], sign, deg)
            self._beside[key] = a
            self._refs.append(a)                  # T10-P-1: an accepted reference (see fly)
        return self._beside[key]

    def lane_side(self, lane):
        xs = sorted(self.plan.lane_x.values())
        return (xs[1] - xs[0]) / 2.0

    def side_options(self, pos):
        if pos[0] == "surveyor":
            return [1, -1] if pos[1] < 8 else [-1, 1]
        return [(1, 0.0), (-1, 0.0), (1, 35.0), (-1, 35.0)]

    def airborne(self, a):
        return a[..., 2] > 0.5

    # ------------------------------------------------------------------ the checks every grant uses
    def _stack(self):
        """All committed tracks as one array (N, n, 3), rebuilt only after a commit."""
        if getattr(self, "_B", None) is None:
            self._B = np.stack([self.R[m] for m in self.names], axis=0)
            self._Bair = self._B[:, :, 2] > 0.5
        return self._B, self._Bair

    def clear(self, name, cand, i_a, i_b, ignore=()):
        """cand (n, 3): the candidate future of `name`. True if over [i_a, i_b) it keeps R_SAFE +
        margin from every other drone's committed track while both are airborne."""
        B, Bair = self._stack()
        keep = np.array([m != name and m not in ignore for m in self.names])
        A = cand[i_a:i_b]
        Aair = A[:, 2] > 0.5
        if not Aair.any():
            return True
        idx = np.nonzero(keep & Bair[:, i_a:i_b].any(axis=1))[0]
        if not len(idx):
            return True
        Bs = B[idx, i_a:i_b]                                    # (k, T, 3)
        d = np.sqrt(((Bs - A[None]) ** 2).sum(axis=2))
        d = np.where(Aair[None, :] & Bair[idx, i_a:i_b], d, np.inf)
        k = int(np.argmin(d))
        j, ti = divmod(k, d.shape[1])
        dmin = float(d[j, ti])
        if dmin < self.lim:
            self.why[name] = f"sep {dmin:.1f} m with {self.names[idx[j]][-2:]} at {self.ts[i_a + ti]:.0f}"
            return False
        return True

    def inside_v(self, X, Y, margin=1.0):
        """Vectorised D55 V + forest square (the fence polygon's shape), margin m inside."""
        v = self.cfg["geofence"]["v"]
        gx, gw, ex, ew = float(v["gcs_x"]), float(v["gcs_half_width_m"]), float(v["edge_x"]), float(v["edge_half_width_m"])
        hw = np.where(X <= gx, gw, gw + (ew - gw) * (X - gx) / (ex - gx))
        corr = (X >= -380 + margin) & (X <= ex) & (np.abs(Y) <= hw - margin)
        forest = (X > ex - margin) & (X <= 250 - margin) & (np.abs(Y) <= 250 - margin) & \
            ((X >= ex + margin) | (np.abs(Y) <= np.interp(ex, [gx, ex], [gw, ew]) - margin))
        return corr | forest

    def fence_ok(self, name, cand, i_a, i_b, step=1):
        A = cand[i_a:i_b]
        air = A[:, 2] > 0.5
        ok = self.inside_v(A[:, 0], A[:, 1])
        bad = np.nonzero(air & ~ok)[0]
        if len(bad):
            i = i_a + int(bad[0])
            self.why[name] = f"fence at {self.ts[i]:.0f} ({cand[i, 0]:.0f},{cand[i, 1]:.0f})"
            return False
        return True

    def radio_ok(self, name, cand, i_a, i_b, step=4, also=None):
        """Everyone airborne joined to the GCS by hops <= HOP_M, with `name` flying cand (vectorised
        over the sampled steps)."""
        B, Bair = self._stack()
        k = self.names.index(name)
        ii = np.arange(i_a, i_b, step)
        if not len(ii):
            return True
        P = B[:, ii].copy()                                     # (N, T, 3)
        P[k] = cand[ii]
        for m, c in (also or {}).items():                      # T10-P-6: other new futures of the same grant
            P[self.names.index(m)] = c[ii]
        air = P[:, :, 2] > 0.5                                  # (N, T)
        G = np.broadcast_to(self.gcs, (1, len(ii), 3))
        Q = np.concatenate([G, P], axis=0).transpose(1, 0, 2)    # (T, N+1, 3)
        D = np.sqrt(((Q[:, :, None] - Q[:, None]) ** 2).sum(axis=3)) <= S["HOP_M"]
        alive = np.concatenate([np.ones((len(ii), 1), bool), air.T], axis=1)   # (T, N+1)
        D &= alive[:, :, None] & alive[:, None, :]
        r = np.zeros_like(alive); r[:, 0] = True
        while True:
            r2 = r | np.einsum("ti,tij->tj", r.astype(np.uint8), D.astype(np.uint8)).astype(bool)
            if (r2 == r).all():
                break
            r = r2
        miss = alive & ~r
        if miss.any():
            ti = int(np.nonzero(miss.any(axis=1))[0][0])
            self.why[name] = f"radio cut at {self.ts[ii[ti]]:.0f}"
            return False
        return True

    def pad_ok(self, name, pad, a, b):
        sep = float(self.cfg["mission"].get("pad_pair_sep_m", 24.0)) if False else 24.0
        for (p, x, y, m) in self.ops:
            if m != name and x < b and a < y and math.dist(p, pad) < sep - 1e-9:
                self.why[name] = f"pad clash with {m[-2:]}"
                return False
        return True

    # ------------------------------------------------------------------ T10-P-1: flyable tracks (L9)
    def fly(self, name, cand, i_from):
        """Make a candidate track FLYABLE before it is checked and committed (design 7.2 item 5).
        T9's builders stitch legs together with jumps (up to 63 m/s for one 0.5 s step) and
        instant turns; a drone cannot follow those, so the checks used to pass a track that was
        never flown. Here a point mass with the drone's own limits (horizontal speed SHAPE_V,
        acceleration SHAPE_A; vertical climb / descent / acceleration) chases the builder's track
        from the drone's committed state at i_from - 1, and the result is what gets checked and
        streamed. Where the builder's track is already flyable and the point mass is on it, the
        track is copied as it is (fast-forward), so only the stitches are re-shaped."""
        if not S["SHAPE"] or i_from <= 1 or i_from >= self.n:
            return cand
        out = cand.copy()
        dt = self.g.dt
        vmax, amax = S["SHAPE_V"], S["SHAPE_A"]
        vup, vdn, az = S["SHAPE_CLIMB"], S["SHAPE_DESCENT"], S["SHAPE_AZ"]
        # where is the builder's own track not flyable? (speed or acceleration over the limits)
        R = cand[i_from - 2:]
        V = np.diff(R, axis=0) / dt                                  # V[k] = speed from k to k+1
        A = np.diff(V, axis=0) / dt
        vh = np.hypot(V[:, 0], V[:, 1])
        ah = np.hypot(A[:, 0], A[:, 1])
        bad = np.zeros(len(R), bool)
        bad[1:] |= (vh > vmax + 0.05) | (V[:, 2] > vup + 0.05) | (V[:, 2] < -vdn - 0.05)
        bad[1:-1] |= (ah > S["SHAPE_A_OK"]) | (np.abs(A[:, 2]) > az + 0.3)
        badi = np.nonzero(bad)[0] + i_from - 2                       # grid indices
        if len(badi) and getattr(self, "_refs", None):
            # a flagged sample where the track (and its neighbours) IS an accepted reference (a
            # place or a beside point) is not re-shaped
            lo, hi = np.maximum(badi - 1, 0), np.minimum(badi + 1, self.n - 1)
            acc = np.zeros(len(badi), bool)
            for ref in self._refs:
                m = ~acc
                if not m.any():
                    break
                k = np.nonzero(m)[0]
                ok = (np.abs(cand[badi[k]] - ref[badi[k]]).max(axis=1) < 1e-6) & \
                     (np.abs(cand[lo[k]] - ref[lo[k]]).max(axis=1) < 1e-6) & \
                     (np.abs(cand[hi[k]] - ref[hi[k]]).max(axis=1) < 1e-6)
                acc[k[ok]] = True
            badi = badi[~acc]
        # the committed state just before i_from
        p = [float(c) for c in cand[i_from - 1]]
        v = [float(c) for c in (cand[i_from - 1] - cand[i_from - 2]) / dt]
        sub = 5
        h = dt / sub
        tau = 0.5
        kp = 1.0
        ab = 0.8 * amax
        lin = ab / (kp * kp)
        i = i_from
        nb = 0                                                       # pointer into badi
        while i < self.n:
            r0, r1 = cand[i - 1], cand[i]
            # fast-forward: on the track, and the next stitch is far away -> copy the track
            while nb < len(badi) and badi[nb] < i:
                nb += 1
            if (abs(p[0] - r0[0]) < 0.05 and abs(p[1] - r0[1]) < 0.05 and abs(p[2] - r0[2]) < 0.05):
                rv = (r1 - r0) / dt
                if abs(v[0] - rv[0]) < 0.1 and abs(v[1] - rv[1]) < 0.1 and abs(v[2] - rv[2]) < 0.1:
                    j = badi[nb] - 3 if nb < len(badi) else self.n
                    if j > i + 1:
                        out[i:j] = cand[i:j]
                        i = j
                        p = [float(c) for c in cand[i - 1]]
                        v = [float(c) for c in (cand[i - 1] - cand[i - 2]) / dt]
                        continue
            if S.get("FLY_DEBUG") and i % 40 == 0:
                print("FLY", i, round(self.ts[i], 1), "err", np.round(np.array(p) - r0, 2), "verr",
                      np.round(np.array(v) - (r1 - r0) / dt, 2), "next bad", badi[nb] if nb < len(badi) else None)
            rd = (cand[min(i + 1, self.n - 1)] - cand[i - 1]) / (2 * dt)        # reference speed
            for s in range(sub):
                f = s / sub                       # the reference at the START of the substep (no lead)
                r = r0 + (r1 - r0) * f
                # horizontal: square-root position controller + feed-forward, then speed and
                # acceleration limits (as the autopilot's own controller, more gently)
                ex, ey = r[0] - p[0], r[1] - p[1]
                e = math.hypot(ex, ey)
                corr = kp * e if e <= lin else math.sqrt(2.0 * ab * (e - lin / 2.0))
                wx = rd[0] + (corr * ex / e if e > 1e-9 else 0.0)
                wy = rd[1] + (corr * ey / e if e > 1e-9 else 0.0)
                w = math.hypot(wx, wy)
                if w > vmax:
                    wx, wy = wx * vmax / w, wy * vmax / w
                axx, ayy = (wx - v[0]) / tau, (wy - v[1]) / tau
                a = math.hypot(axx, ayy)
                if a > amax:
                    axx, ayy = axx * amax / a, ayy * amax / a
                v0x, v0y = v[0], v[1]
                v[0] += axx * h
                v[1] += ayy * h
                p[0] += 0.5 * (v0x + v[0]) * h
                p[1] += 0.5 * (v0y + v[1]) * h
                # vertical
                ez = r[2] - p[2]
                cz = 1.0 * ez if abs(ez) <= az else math.copysign(math.sqrt(2.0 * 0.8 * az * (abs(ez) - az / 2.0)), ez)
                wz = max(-vdn, min(vup, rd[2] + cz))
                dvz = max(-az * h, min(az * h, (wz - v[2]) / tau * h))
                v0z = v[2]
                v[2] += dvz
                p[2] += 0.5 * (v0z + v[2]) * h
                if p[2] < 0.0:
                    p[2], v[2] = 0.0, max(0.0, v[2])
            out[i] = p
            i += 1
            self._fly_steps = getattr(self, "_fly_steps", 0) + 1
        return out

    def commit(self, name, cand, i_from):
        if i_from <= self.sent[name]:
            # the commit rule: never change what was already streamed
            if not np.allclose(cand[:self.sent[name] + 1], self.R[name][:self.sent[name] + 1]):
                self.metrics["commit_violations"] += 1
        self.R[name][i_from:] = cand[i_from:]
        self._B = None

    # ------------------------------------------------------------------ track builders (T9's shapes)
    def spare_track(self, name, pos, side, t_lift, H, opt=(0.0, 0.0)):
        """Pad -> climb -> corridor at the OUT layer -> ride -> down beside the worker by H ->
        hold beside forever (moving with the line / chain). Returns (cand, arrive_t)."""
        sp, sc, g = self.sp, self.sc, self.g
        pad = self.pads_now(name)
        L = t_lift - sc.overhead                       # T9 builders count the arming overhead from L
        if pos[0] == "surveyor":
            tr, info = sp.spare_surveyor_track(name, pos[1], pad, L, H, 0.0, side=side * self.lane_side(pos[1]),
                                               lock_dx=float(opt[0]), wait_back=float(opt[1]))
        else:
            tr, info = sp.spare_relay_track(name, pos[1], pad, L, H, side=side[0], side_deg=side[1])
        cand = self.R[name].copy()
        iH = self.i(H)
        b = self.beside(pos, side)
        j0 = tr.i0
        k = min(iH, tr.i1)
        if k <= j0:
            return cand, math.inf
        cand[j0:k] = tr.xyz[:k - j0]
        cand[k:] = b[k:]
        return cand, info.get("arrive_t", math.inf)

    def pads_now(self, name):
        return self.pads[name]

    def home_track(self, name, pos, H, fix):
        """The tired worker of `pos` from H: T9's climb + ride home to the corridor, then legs at
        the HOME layer to hold fix `fix`, hold there forever."""
        sp, sc, g = self.sp, self.sc, self.g
        dummy = (-356.0, 0.0)
        if pos[0] == "surveyor":
            sp.tired_surveyor_track(name, pos[1], H, dummy)
            core = sp._core_cache[("S", pos[1], round(H, 3))]
        else:
            leave_t = H + (sc.leave_z - sc.alt) / sc.climb
            sp.tired_relay_track(name, pos[1], H, dummy, leave_t)
            core = sp._core_cache[("R", pos[1], round(H, 3), round(leave_t, 3))]
        i0, pts, t_exit, corners = core
        return self._legs_to_fix(name, i0, pts, t_exit, corners, fix)

    def _legs_to_fix(self, name, i0, pts, t_exit, corners, fix):
        sc = self.sc
        cand = self.R[name].copy()
        P = np.array(pts, float).reshape(-1, 3)[:max(0, self.n - i0)]
        if len(P):
            cand[i0:i0 + len(P)] = P
        q = self.fix_xy(fix)
        legs_pts = list(corners) + [q]
        legs = [self.sst(math.dist(a, b), sc.v, sc.start_a, sc.a) for a, b in zip(legs_pts, legs_pts[1:])]
        t_fix = t_exit + sum(legs)
        for i in range(i0 + len(P), self.n):
            t = self.ts[i]
            if t < t_fix:
                tt, k = t - t_exit, 0
                while k < len(legs) - 1 and tt > legs[k]:
                    tt -= legs[k]
                    k += 1
                x, y = self.leg_xy(legs_pts[k], legs_pts[k + 1], sc.v, sc.start_a, sc.a, tt)
                cand[i] = (x, y, sc.back_alt)
            else:
                cand[i] = (q[0], q[1], sc.back_alt)
        return cand, t_fix

    def beside_home_track(self, name, t_go, fix):
        """A spare that is out (beside, or still riding) at the mission end: straight up where it
        is (moving with what it follows) to the HOME layer, then T9's home ride from there."""
        from mission.swaps import Rider
        sp, sc, g = self.sp, self.sc, self.g
        i_go = self.i(t_go)
        p = self.R[name][i_go]
        dz = sc.back_alt - p[2]
        t_up = t_go + max(0.0, dz) / sc.climb
        i_up = self.i(t_up)
        cand = self.R[name].copy()
        for i in range(i_go, i_up + 1):
            cand[i, :2] = self.R[name][i, :2]
            cand[i, 2] = p[2] + (self.ts[i] - t_go) * sc.climb if dz > 0 else p[2]
        x, y = cand[i_up, :2]
        if x > -250.0:
            yl, vyl = sp.line.yv(t_up)
            samples, r = sp._rider_samples("home", t_up, x, y, sc.west_x, vy=0.0)
            pts = [(sx, sy, sc.back_alt) for (_t, sx, sy) in samples]
            i0 = g.i(samples[0][0])
            cand_pts = pts
            corners = [(r.x, r.y)]
            t_exit = r.t
        else:
            i0, cand_pts, t_exit, corners = i_up + 1, [], self.ts[i_up], [(x, y)]
        cand[i_go:i_up + 1] = cand[i_go:i_up + 1]
        c2, t_fix = self._legs_to_fix(name, i0, cand_pts, t_exit, corners, fix) if cand_pts else \
            self._legs_to_fix(name, i_up + 1, [], t_exit, corners, fix)
        c2[:i0] = cand[:i0]
        return c2, t_fix

    def slide_track(self, name, pos, side, H, base=None):
        """The spare from beside into the place, starting at H (T9's slide), then the place forever."""
        sp, sc = self.sp, self.sc
        cand = (self.R[name] if base is None else base).copy()
        b, P = self.beside(pos, side), self.places[pos]
        if pos[0] == "surveyor":
            t_s = H + sc.slide_wait_s
            dist = abs(self.lane_side(pos[1]))
        else:
            t_s = sp.relay_slide_t(H)
            dist = sc.relay_side_m
        i0 = self.i(H)
        i_end = min(self.n, self.i(t_s + self.sst(dist, sc.slide_v, sc.slide_a, sc.slide_a)) + 2)
        for i in range(i0, i_end):
            t = self.ts[i]
            f = min(1.0, self.ssd(t - t_s, dist, sc.slide_v, sc.slide_a, sc.slide_a) / dist) if t > t_s else 0.0
            cand[i] = (1 - f) * b[i] + f * P[i]
        cand[i_end:] = P[i_end:]
        return cand

    def descent_track(self, name, fix, pad, t_go, base=None):
        """Hold fix -> over the pad at the HOME layer (queue speed) -> guided descent to land_from ->
        LAND (nominal in the track; the pad window is reserved for the longest LAND)."""
        sc = self.sc
        cand = (self.R[name] if base is None else base).copy()
        q = self.fix_xy(fix)
        T1 = self.sst(math.dist(q, pad), sc.queue_v, sc.queue_a, sc.queue_a)
        t_down = t_go + T1
        T_desc = self.sp._descent_s(sc.back_alt - sc.land_from)
        t_lm = t_down + T_desc
        land_max = S["LAND_S"][1]
        land_nom = 0.5 * (S["LAND_S"][0] + S["LAND_S"][1])
        for i in range(self.i(t_go), self.n):
            t = self.ts[i]
            if t < t_down:
                x, y = self.leg_xy(q, pad, sc.queue_v, sc.queue_a, sc.queue_a, t - t_go)
                z = sc.back_alt
            elif t < t_lm:
                x, y = pad
                z = sc.back_alt - (sc.back_alt - sc.land_from) * (t - t_down) / T_desc
            else:
                x, y = pad
                z = max(0.0, sc.land_from * (1 - (t - t_lm) / land_nom))
            cand[i] = (x, y, z)
        t_low = t_down + T_desc * (sc.back_alt - sc.low_z) / (sc.back_alt - sc.land_from)
        return cand, t_low, t_lm, t_lm + land_max

    def low_times(self, cand, i_go, t_low, t_lm):
        """T10-P-1: the pad times of a descent read from the (shaped) track itself: below low_z
        from t_low, at land_from (LAND starts) at t_lm; the pad is booked to t_lm + the longest LAND."""
        if not S["SHAPE"]:
            return t_low, t_lm, t_lm + S["LAND_S"][1]
        z = cand[i_go:, 2]
        k = np.nonzero(z < self.sc.low_z)[0]
        if len(k):
            t_low = self.ts[i_go + int(k[0])]
        k = np.nonzero(z <= self.sc.land_from + 0.05)[0]
        if len(k):
            t_lm = self.ts[i_go + int(k[0])]
        return t_low, t_lm, t_lm + S["LAND_S"][1]

    def fix_xy(self, k):
        return S["FIXES"][k] if isinstance(k, int) else k

    # ------------------------------------------------------------------ the strategic layer
    def deadline(self, n, pos):
        return self.takeoff[n] + self.sc.cap_s - self.sp.home_time(*pos) - self.sc.reserve_s

    def edf_jobs(self):
        """A simple strategic plan: one handover at most every G_S seconds; at each beat the
        position whose holder's deadline is earliest and who cannot last to the end."""
        need = self.sp.end_need()
        hold_to = {p: self.takeoff[self.holder[p]] for p in self.holder}
        H = S["START_AT"] + 120.0
        jobs = []
        while H < self.t_end - 60:
            cands = []
            for p, tk in hold_to.items():
                if tk + self.sc.cap_s < need[p]:
                    dl = tk + self.sc.cap_s - self.sp.home_time(*p) - self.sc.reserve_s
                    cands.append((dl, p))
            if not cands:
                break
            dl, p = min(cands)
            # as late as the deadline allows, but not before the beat (packs the batteries' use)
            if dl - 60 > H + S["G_S"] * 3:
                H = max(H, dl - 60 - S["G_S"] * 3)
            jobs.append(dict(pos=p, H=H))
            hold_to[p] = H - (160.0 if p[0] == "surveyor" else 80.0)
            H += S["G_S"]
        return jobs

    def live_jobs(self, t):
        """LIVE strategic layer (jobs_mode "live"): every tick, (1) every position whose next holder
        cannot last to the end gets a job, with the deadline of that holder (take-off + cap - trip
        home - reserve); (2) the handover times of the jobs not started yet are re-planned
        backwards from their deadlines: as late as deadline - SLACK_S, and at least G_S apart from
        the next later one (earliest-deadline-first, latest start). Nothing here moves a drone."""
        sc = self.sc
        for p in list(self.holder):
            js = [j for j in self.jobs if j["pos"] == p and j["state"] in ("planned", "prep", "out", "above")]
            if js:
                continue
            h = self.holder[p]
            tk = self.takeoff[h]
            if tk + sc.cap_s >= self.need[p]:
                continue
            dl = tk + sc.cap_s - self.sp.home_time(*p) - sc.reserve_s
            self.jobs.append(dict(pos=p, H=dl - S["SLACK_S"], deadline=dl, state="planned", H0=None,
                                  num=len(self.jobs) + 1))
        for j in self.jobs:
            if j["state"] in ("prep", "out") and "deadline" in j:
                pass
        planned = sorted([j for j in self.jobs if j["state"] == "planned"], key=lambda j: -j["deadline"])
        fixed = sorted(j["H"] for j in self.jobs if j["state"] in ("prep", "out", "above"))
        nxt = math.inf
        for j in planned:
            # (D63: no handover after the mission end; the last one is planned before it)
            H = min(j["deadline"] - S["SLACK_S"], nxt - S["G_S"], self.t_end - S["END_MARGIN_S"])
            for fH in fixed:                       # keep G_S from the handovers already under way
                if abs(H - fH) < S["G_S"]:
                    H = min(H, fH - S["G_S"])
            earliest = t + self.lead(j) + S["EXTRA_LEAD_S"] + S["PREP_LEAD_S"]
            j["H"] = max(H, earliest)
            if j["H0"] is None:
                j["H0"] = j["H"]
            nxt = j["H"]

    # ------------------------------------------------------------------ one tick of the conductor
    def tick(self, t):
        sc = self.sc
        if self.jobs_mode == "live" and t < self.t_end:
            self.live_jobs(t)
        i_new = self.i(t + S["SNIP_S"])            # grants take effect from here (after what was streamed)
        # 0. DESCENT grants first (a drone landing frees a pad and a fix; its battery is the oldest): oldest battery first
        hold = [n for n in self.names if self.state[n] == "home" and self.R[n][self.i(t)][2] > 0.5
                and self._at_fix(n, t)]
        hold.sort(key=lambda m: self.takeoff[m])
        for n in hold:
            fix = self.fix_of[n]
            t_go = t + S["SNIP_S"]
            pads = self.free_pads()
            pads.sort(key=lambda p: math.dist(p, self.fix_xy(fix)))
            done = False
            for pad in pads[:10]:
                cand, t_low, t_lm, t_land_max = self.descent_track(n, fix, pad, t_go)
                cand = self.fly(n, cand, self.i(t_go))
                t_low, t_lm, t_land_max = self.low_times(cand, self.i(t_go), t_low, t_lm)
                if self.pad_ok(n, pad, t_low, t_land_max) and self.clear(n, cand, self.i(t_go), self.n):
                    self.commit(n, cand, self.i(t_go))
                    self.ops.append((pad, t_low, t_land_max, n))
                    self.state[n] = "descend"
                    self.land_pad = getattr(self, "land_pad", {})
                    self.land_pad[n] = pad
                    self.touch_t = getattr(self, "touch_t", {})
                    self.touch_t[n] = t_lm + 0.5 * (S["LAND_S"][0] + S["LAND_S"][1])
                    self.fix_of.pop(n, None)
                    self.metrics["grants_descent"] += 1
                    self.log(t, f"DESCENT {n[-2:]} to pad {pad} touch ~{t_lm:.0f}")
                    done = True
                    break
            if not done:
                self.metrics["refused_descent"] += 1
                if self.v and int(t) % 20 == 0:
                    self.log(t, f"  (descent refused {n[-2:]} at fix {fix}: {self.why.get(n)})")
        # 1. jobs: tell a spare to prepare
        for j in self.jobs:
            if j["state"] != "planned" or t >= self.t_end:
                continue
            lead = self.lead(j) + S["EXTRA_LEAD_S"]
            if t >= j["H"] - lead - S["PREP_LEAD_S"] and (self.jobs_mode != "live" or
                                                          j is min((x for x in self.jobs if x["state"] == "planned"), key=lambda x: x["H"])):
                free = [n for n in self.spares if self.state[n] == "ground" and self.ready_t[n] <= t]
                if not free:
                    j["wait_spare"] = j.get("wait_spare", 0) + 1
                    continue
                n = min(free, key=lambda m: (self.ready_t[m], m))
                self.state[n] = "prep"
                j["spare"], j["state"] = n, "prep"
                j["prep_done"] = t + self.rng.uniform(*S["PREP_S"])
                j["prep_t"] = t
                j["lift_planned"] = j["H"] - lead
                j["asked_since"] = None
        # 2. LIFT grants (T10-P-7: earliest deadline first, so a late job gets the airspace before
        #    a job that still has slack; it was the job list's order)
        for j in sorted(self.jobs, key=lambda x: x.get("deadline", x["H"])):
            if j["state"] != "prep" or t < j["prep_done"] or t < j.get("next_try", 0.0):
                continue
            n = j["spare"]
            t_lift = t + S["SNIP_S"]
            if t_lift < j["lift_planned"]:
                continue
            ok = self.try_lift(j, n, t, t_lift, i_new)
            if not ok:
                self.metrics["refused_lift"] += 1
                j["next_try"] = t + S["RETRY_S"]
                if j["asked_since"] is None:
                    j["asked_since"] = t
        # 3. HANDOVER: a job reserved whole at its LIFT just happens at H (bookkeeping only)
        for j in self.jobs:
            if j["state"] == "out" and j.get("committed") and t >= j["H"]:
                n, pos, old = j["spare"], j["pos"], j["tired"]
                self.state[old], self.state[n] = "home", "work"
                self.holder[pos] = n
                self.pos_of[n] = pos
                self.pos_of.pop(old, None)
                j.update(state="done", H_done=j["H"])
                if j["H"] > self.deadline(old, pos):
                    self.metrics["jobs_late"] += 1
                self.metrics["grants_handover"] += 1
                self.log(t, f"HANDOVER {fmt(pos)} {old[-2:]} -> {n[-2:]} at {j['H']:.0f} (reserved at lift), fix {j['fix']}")
        # 3b. HANDOVER grants (when jobs are not reserved whole at the lift)
        for j in self.jobs:
            if j["state"] != "out" or j.get("committed") or t + S["SNIP_S"] < j["H"]:
                continue
            H = max(j["H"], t + S["SNIP_S"])
            n, pos = j["spare"], j["pos"]
            old = self.holder[pos]
            rs = j.setdefault("ho_refusals", {})
            fixes = self.free_fixes()
            if not fixes:
                self.metrics["refused_handover"] += 1
                rs["no fix"] = rs.get("no fix", 0) + 1
                continue
            i_h = self.i(H)
            cand_new = self.fly(n, self.slide_track(n, pos, j["side"], H), i_h)
            ok = False
            direct = None
            # first choice: straight home to a free pad (no hold); then the free hold fixes
            options = []
            if S.get("DIRECT_HOME", True):
                pads = sorted(self.free_pads(), key=lambda p: (abs(p[1]), p[0]))[:S.get("DIRECT_PADS", 4)]
                options += [("pad", p) for p in pads]
            options += [("fix", f) for f in fixes]
            for kind, fix in options:
                if kind == "pad":
                    c1, t_arr = self.home_track(old, pos, H, fix)
                    cand_old, t_low, t_lm, t_max = self.descent_track(old, fix, fix, t_arr, base=c1)
                    if not self.pad_ok(old, fix, t_low, t_max):
                        rs["pad"] = rs.get("pad", 0) + 1
                        continue
                    t_fix = t_lm
                else:
                    cand_old, t_fix = self.home_track(old, pos, H, fix)
                cand_old = self.fly(old, cand_old, i_h)
                # both futures together: the old one against everyone but the spare, then the spare
                # against everyone with the old one already in its new future
                if not self.fence_ok(old, cand_old, i_h, self.i(t_fix + 2)):
                    rs["fence"] = rs.get("fence", 0) + 1
                    continue
                if not self.clear(old, cand_old, i_h, self.n, ignore=(n,)):
                    w = self.why[old].split(" with ")[1].split(" ")[0]
                    k = "old sep:" + w + ":" + self.state[[m for m in self.names if m.endswith(w)][0]]
                    rs[k] = rs.get(k, 0) + 1
                    continue
                if not self.fence_ok(n, cand_new, i_h, self.i(H + 25)):
                    rs["new fence"] = rs.get("new fence", 0) + 1
                    continue
                keep = self.R[old].copy()
                self.R[old][i_h:] = cand_old[i_h:]
                self._B = None
                ok_new = self.clear(n, cand_new, i_h, self.n)
                if not ok_new:
                    w = self.why[n].split(" with ")[1].split(" ")[0]
                    k = "new sep:" + w + ":" + self.state[[m for m in self.names if m.endswith(w)][0]]
                    rs[k] = rs.get(k, 0) + 1
                # T10-P-6: radio with BOTH new futures (the tired drone home AND the spare slid into
                # the place); judged with the spare still beside, lane 0's handover in the column
                # layout was refused 1,929 times (the beside point is 53 m from relay 2's column)
                ok_r = ok_new and self.radio_ok(old, cand_old, i_h, self.n, step=8, also={n: cand_new})
                if ok_new and not ok_r:
                    rs["radio"] = rs.get("radio", 0) + 1
                self.R[old] = keep
                self._B = None
                if ok_r:
                    ok = True
                    if kind == "pad":
                        direct = (fix, t_low, t_max, t_lm)
                    break
            if not ok:
                self.metrics["refused_handover"] += 1
                continue
            self.commit(old, cand_old, i_h)
            self.commit(n, cand_new, i_h)
            self.state[old], self.state[n] = "home", "work"
            if direct:
                pad, t_low, t_max, t_lm = direct
                self.ops.append((pad, t_low, t_max, old))
                self.state[old] = "descend"
                self.land_pad = getattr(self, "land_pad", {})
                self.land_pad[old] = pad
                self.touch_t = getattr(self, "touch_t", {})
                self.touch_t[old] = t_lm + 0.5 * (S["LAND_S"][0] + S["LAND_S"][1])
                self.metrics["direct_home"] = self.metrics.get("direct_home", 0) + 1
            else:
                self.fix_of[old] = fix
            self.holder[pos] = n
            self.pos_of[n] = pos
            self.pos_of.pop(old, None)
            j.update(state="done", H_done=H, tired=old)
            if H > self.deadline(old, pos):
                self.metrics["jobs_late"] += 1
            self.metrics["grants_handover"] += 1
            self.log(t, f"HANDOVER {fmt(pos)} {old[-2:]} -> {n[-2:]} at {H:.0f}, " + (f"direct to pad {fix}" if direct else f"fix {fix}"))
        self.certify(t)
        if int(t) % 5 == 0:
            self.watch(t)
        # 4. mission end: RECALL (spares out first, then surveyors east first, then relays far first)
        if t >= self.t_end:
            self.recall(t)

    def try_lift(self, j, n, t, t_lift, i_new):
        """LIFT grant: the spare's whole flight to beside its worker, and its wait there until the
        handover + CHECK_TAIL_S, for each side option and handover shift, first that passes."""
        sc = self.sc
        low = (t_lift, t_lift + sc.low_z / sc.climb + (2.0 if S["SHAPE"] else 0.0))   # (shaped climb lags ~1.3 s)
        rs = j.setdefault("refusals", {})
        if not self.pad_ok(n, self.pads_now(n), *low):
            rs["pad"] = rs.get("pad", 0) + 1
            return False
        base_H = j["H"]
        opts = S["RIDE_OPTS"] if j["pos"][0] == "surveyor" else [[0, 0]]
        for side in self.side_options(j["pos"]):
          for opt in opts:
            _c, arrive = self.spare_track(n, j["pos"], side, t_lift, max(base_H, t_lift + 600.0), opt)
            if not math.isfinite(arrive):
                self.why[n] = "never reaches the beside point"
                continue
            early = S["EARLY_DOWN"] and j["pos"][0] == "surveyor"
            H0 = max(base_H, arrive + 8.0)
            if early:
                # the moment the rider is over its beside x (start of T9's "join"): come down there
                # (27.7 m from both neighbouring lanes' workers) instead of waiting on the scaled
                # line at the OUT layer, where every later rider to a lane further east must pass
                bx = self.beside(j["pos"], side)[0, 0]
                xs = _c[i_new:, 0]
                k = np.nonzero((np.abs(xs - bx) < 1.0) & (_c[i_new:, 2] > sc.out_alt - 0.5))[0]
                if len(k):
                    t_x = self.ts[i_new + int(k[0])]
                    H0 = t_x + (sc.out_alt - sc.alt) / sc.descent + sc.settle + sc.handover_s
            for dh in S["H_SHIFTS"]:
                Hb = H0 + dh              # the track is built for this handover time ...
                # ... and (EARLY_DOWN, lanes) the spare is down at 20 m beside from then on, out of
                # the OUT layer where it would block the spares riding further east; the handover
                # itself stays at the planned time
                Hx = max(base_H, Hb) if early else Hb
                cand, arr = self.spare_track(n, j["pos"], side, t_lift, Hb, opt)
                if not math.isfinite(arr) or arr > Hb - 2.0:
                    continue
                cand = self.fly(n, cand, i_new)
                i_b = min(self.n, self.i(Hx + S["CHECK_TAIL_S"]))
                ok_f = self.fence_ok(n, cand, i_new, i_b)
                ok_c = ok_f and self.clear(n, cand, i_new, i_b)
                if ok_f and not ok_c:
                    who = self.why[n].split(" with ")[1].split(" ")[0]
                    key = "sep:" + who + ":" + (self.state.get([m for m in self.names if m.endswith(who)][0], "?"))
                    rs[key] = rs.get(key, 0) + 1
                elif not ok_f:
                    rs["fence"] = rs.get("fence", 0) + 1
                if ok_c and self.radio_ok(n, cand, i_new, i_b):
                    if S["JOB_AT_LIFT"]:
                        got = self.whole_job(j, n, side, cand, Hx, i_new, rs)
                        if got is None:
                            continue
                        cand = got
                    self.commit(n, cand, i_new)
                    self.ops.append((self.pads_now(n), low[0], low[1], n))
                    self.state[n] = "out"
                    self.takeoff[n] = t_lift
                    if Hx > base_H + 1:
                        self.metrics["handover_shift_s"] = self.metrics.get("handover_shift_s", 0.0) + Hx - base_H
                    j.update(state="out", side=side, H=Hx, lift=t_lift, arrive=arr, opt=opt, cert_to=i_b)
                    self.metrics["grants_lift"] += 1
                    self.log(t, f"LIFT {n[-2:]} for {fmt(j['pos'])} side {side} H {Hx:.0f}")
                    return True
        return False

    def whole_job(self, j, n, side, cand, Hx, i_new, rs):
        """JOB_AT_LIFT: the LIFT grant reserves the WHOLE job at once - the spare's flight, its slide
        into the place at Hx and the place for ever, AND the tired drone's climb-out at Hx, ride
        home and legs to a hold fix (reserved from now). So no later grant can block the handover
        and no wait beside has to be extended. Returns the spare's full track (the tired drone's
        is committed here too), or None."""
        pos = j["pos"]
        old = self.holder[pos]
        full = self.slide_track(n, pos, side, Hx, base=cand)
        i_h = self.i(Hx)
        if not self.fence_ok(n, full, i_h, self.i(Hx + 25)):
            rs["slide fence"] = rs.get("slide fence", 0) + 1
            return None
        for fix in self.free_fixes()[:S["JOB_FIXES"]]:
            cand_old, t_fix = self.home_track(old, pos, Hx, fix)
            if not self.fence_ok(old, cand_old, i_h, self.i(t_fix + 2)):
                rs["old fence"] = rs.get("old fence", 0) + 1
                continue
            if not self.clear(old, cand_old, i_h, self.n, ignore=(n,)):
                rs["old sep"] = rs.get("old sep", 0) + 1
                continue
            keep = self.R[old].copy()
            self.R[old][i_h:] = cand_old[i_h:]
            self._B = None
            ok = self.clear(n, full, i_new, self.n) and self.radio_ok(old, cand_old, i_h, self.n, step=8)
            self._B = None
            if not ok:
                self.R[old] = keep
                rs["job sep/radio"] = rs.get("job sep/radio", 0) + 1
                continue
            self.R[old] = keep
            self.commit(old, cand_old, i_h)
            self.fix_of[old] = fix
            j.update(committed=True, tired=old, fix=fix)
            return full
        if not self.free_fixes():
            rs["no fix"] = rs.get("no fix", 0) + 1
        return None

    # ------------------------------------------------------------------ R6: certify the waits beside
    def certify(self, t):
        """A spare's wait beside its worker was checked only to H + CHECK_TAIL_S when it was granted.
        Every tick, a wait that is certified for less than CERT_AHEAD_S more is checked for the next
        CERT_STEP_S on the track it already has; if that fails, the spare RETREATS (straight up to
        the OUT layer, then above its worker's place for a relay), a new safe wait; from there a
        REJOIN grant brings it down beside again for a new handover time."""
        sc = self.sc
        i1 = self.i(t + S["SNIP_S"])
        for j in self.jobs:
            if j["state"] not in ("out", "above") or j.get("committed"):
                continue
            n = j["spare"]
            if j["state"] == "above":
                if t >= j.get("next_try", 0):
                    if not self.try_rejoin(j, n, t):
                        j["next_try"] = t + S["RETRY_S"]
            if j["cert_to"] >= self.i(t + S["SNIP_S"] + S["CERT_AHEAD_S"]):
                continue
            a = j["cert_to"]
            b = min(self.n, a + int(S["CERT_STEP_S"] / self.g.dt))
            R = self.R[n]
            if self.fence_ok(n, R, a, b) and self.clear(n, R, a, b) and self.radio_ok(n, R, a, b):
                j["cert_to"] = b
                continue
            self.metrics["cert_fail"] = self.metrics.get("cert_fail", 0) + 1
            # T10-P-2 (R6's hole): a ladder of ways out, tried EVERY tick while the certified part
            # still covers the commit horizon (CERT_AHEAD_S = 45 s gives ~39 tries, not one):
            #   1. RETREAT straight up to the OUT layer (as before);
            #   2. ESCAPE home: up to the HOME layer and home to a free hold fix, checked to the
            #      end of the mission (a full R3 safe wait: nothing left to re-certify); the job
            #      goes back to "planned" and another spare takes it.
            # Only when every way out was refused on every tick until the certified part runs out
            # is the wait lost (counted as cert_lost; must be 0).
            if j["state"] == "out":
                cand = self.fly(n, self.retreat_track(n, j, t), i1)
                b2 = min(self.n, i1 + int(S["CERT_STEP_S"] / self.g.dt) * 2)
                if self.fence_ok(n, cand, i1, b2) and self.clear(n, cand, i1, b2) and self.radio_ok(n, cand, i1, b2):
                    self.commit(n, cand, i1)
                    j.update(state="above", cert_to=b2)
                    self.metrics["retreats"] = self.metrics.get("retreats", 0) + 1
                    self.log(t, f"RETREAT {n[-2:]} ({fmt(j['pos'])}) up to the OUT layer")
                    continue
            why_retreat = self.why.get(n)
            last = j["cert_to"] <= i1 + int(S["ESCAPE_LAST_S"] / self.g.dt)
            if S["ESCAPE_HOME"] and last and self.escape_home(j, n, t):
                continue
            if j["cert_to"] > i1 + 1:
                j.setdefault("cert_tries", 0)
                j["cert_tries"] += 1
                continue                     # still certified past the commit horizon: try again next tick
            self.metrics["cert_lost"] = self.metrics.get("cert_lost", 0) + 1
            self.log(t, f"!! no certified wait for {n[-2:]} ({fmt(j['pos'])}): ext/retreat {why_retreat}; "
                        f"home {self.why.get(n)}")
            j["cert_to"] = b                 # (prototype: counted; the real one must never get here)

    def escape_home(self, j, n, t):
        """T10-P-2: the spare gives up its job: up to the HOME layer where it is and home to a free
        hold fix (T9's home ride), checked like a RECALL to the end of the mission. The job is
        planned again (another spare, a later time)."""
        H = t + S["SNIP_S"]
        i_h = self.i(H)
        for fix in self.free_fixes():
            try:
                cand, t_fix = self.beside_home_track(n, H, fix)
            except Exception as e:             # (T9's rider found no way home from here)
                self.why[n] = f"no home ride: {e}"
                return False
            cand = self.fly(n, cand, i_h)
            if self.fence_ok(n, cand, i_h, self.i(t_fix + 2)) and self.clear(n, cand, i_h, self.n) and \
                    self.radio_ok(n, cand, i_h, self.n, step=8):
                self.commit(n, cand, i_h)
                self.fix_of[n] = fix
                self.state[n] = "home"
                for k in ("spare", "side", "lift", "arrive", "opt", "cert_to", "next_try", "prep_done"):
                    j.pop(k, None)
                j.update(state="planned", H0=None)
                self.metrics["escapes"] = self.metrics.get("escapes", 0) + 1
                self.log(t, f"ESCAPE {n[-2:]} ({fmt(j['pos'])}) home to fix {fix}; job planned again")
                return True
        if not self.free_fixes():
            self.why[n] = "no free fix"
        return False

    def above_xy(self, j, i):
        pos = j["pos"]
        return self.places[pos][i, :2] if pos[0] == "relay" else self.beside(pos, j["side"])[i, :2]

    def retreat_track(self, n, j, t):
        """From the committed point at t + SNIP: straight up to the OUT layer (following the beside
        point), then (relay) over to above the place at slide speed; wait there for ever."""
        sc = self.sc
        i1 = self.i(t + S["SNIP_S"])
        cand = self.R[n].copy()
        z0 = cand[i1, 2]
        Tc = max(0.0, (sc.out_alt - z0) / sc.climb)
        b = self.beside(j["pos"], j["side"])
        dist = sc.relay_side_m if j["pos"][0] == "relay" else 0.0
        for i in range(i1, self.n):
            tt = self.ts[i] - self.ts[i1]
            z = min(sc.out_alt, z0 + sc.climb * tt)
            f = 0.0
            if dist > 0 and tt > Tc:
                f = min(1.0, self.ssd(tt - Tc, dist, sc.slide_v, sc.slide_a, sc.slide_a) / dist)
            xy = (1 - f) * b[i, :2] + f * self.above_xy(j, i)
            cand[i] = (xy[0], xy[1], z)
        return cand

    def try_rejoin(self, j, n, t):
        """From above (OUT layer): over to above the beside point, down to 20 m by H', wait
        beside; checked until H' + CHECK_TAIL_S (like a LIFT)."""
        sc = self.sc
        i1 = self.i(t + S["SNIP_S"])
        t1 = self.ts[i1]
        dist = sc.relay_side_m if j["pos"][0] == "relay" else 0.0
        Tm = self.sst(dist, sc.slide_v, sc.slide_a, sc.slide_a) if dist else 0.0
        Td = (sc.out_alt - sc.alt) / sc.descent
        for side in ([j["side"]] + [x for x in self.side_options(j["pos"]) if x != j["side"]]):
            b = self.beside(j["pos"], side)
            for dh in S["H_SHIFTS"]:
                Hx = t1 + Tm + Td + sc.settle + sc.handover_s + dh
                cand = self.R[n].copy()
                for i in range(i1, self.n):
                    tt = self.ts[i] - t1
                    f = min(1.0, self.ssd(tt, dist, sc.slide_v, sc.slide_a, sc.slide_a) / dist) if dist else 1.0
                    xy = (1 - f) * self.above_xy(j, i) + f * b[i, :2]
                    z = sc.out_alt if self.ts[i] < Hx - sc.handover_s - sc.settle - Td else \
                        max(sc.alt, sc.out_alt - sc.descent * (self.ts[i] - (Hx - sc.handover_s - sc.settle - Td)))
                    cand[i] = (xy[0], xy[1], z)
                ib = min(self.n, self.i(Hx + S["CHECK_TAIL_S"]))
                cand = self.fly(n, cand, i1)
                if self.fence_ok(n, cand, i1, ib) and self.clear(n, cand, i1, ib) and self.radio_ok(n, cand, i1, ib):
                    self.commit(n, cand, i1)
                    j.update(state="out", side=side, H=Hx, cert_to=ib)
                    self.metrics["rejoins"] = self.metrics.get("rejoins", 0) + 1
                    self.log(t, f"REJOIN {n[-2:]} ({fmt(j['pos'])}) side {side} H {Hx:.0f}")
                    return True
        return False

    def watch(self, t):
        """Every tick: are all committed tracks still clear of each other over the next WATCH_S?
        (Only the beside waits are not reserved for ever; this is where a late handover would show.)"""
        a, b = self.i(t + S["SNIP_S"]), self.i(t + S["WATCH_S"])
        A = np.stack([self.R[m][a:b] for m in self.names], axis=1)
        air = A[:, :, 2] > 0.5
        worst = math.inf
        for k in range(len(self.names)):
            d = np.linalg.norm(A[:, k + 1:] - A[:, k:k + 1], axis=2)
            d = np.where(air[:, k:k + 1] & air[:, k + 1:], d, np.inf)
            if d.size:
                worst = min(worst, float(d.min()))
        if worst < self.lim:
            self.metrics["watch_warnings"] = self.metrics.get("watch_warnings", 0) + 1
            self.metrics["watch_worst_m"] = round(min(self.metrics.get("watch_worst_m", 1e9), worst), 1)

    def _at_fix(self, n, t):
        if n not in self.fix_of:
            return False
        q = self.fix_xy(self.fix_of[n])
        p = self.R[n][self.i(t + S["SNIP_S"])]
        return abs(p[0] - q[0]) < 0.5 and abs(p[1] - q[1]) < 0.5

    def free_fixes(self):
        used = set(self.fix_of.values())
        return [k for k in range(len(S["FIXES"])) if k not in used]

    def free_fix(self):
        used = set(self.fix_of.values())
        for k in range(len(S["FIXES"])):
            if k not in used:
                return k
        return None

    def free_pads(self):
        taken = set()
        for m in self.names:
            if self.state[m] in ("ground", "prep", "landed"):
                taken.add(self.pads_now(m))
        for m, p in getattr(self, "land_pad", {}).items():
            if self.state[m] == "descend":
                taken.add(p)
        return [p for p in self.all_pads if p not in taken]

    def lead(self, j):
        """How long before H the spare must lift (cached per position: a surveyor ~ 150 s)."""
        key = j["pos"]
        if not hasattr(self, "_lead"):
            self._lead = {}
        if key not in self._lead:
            n = self.spares[0]
            best = None
            for L in range(60, 400, 5):
                ok = True
                for H in (900.0, 926.0):
                    side = self.side_options(key)[0]
                    _c, arrive = self.spare_track(n, key, side, H - L, H)
                    if arrive > H - 10:
                        ok = False
                if ok:
                    best = L
                    break
            self._lead[key] = float(best or 300)
        return self._lead[key]

    def recall(self, t):
        if not hasattr(self, "recall_q"):
            for j in self.jobs:
                if j["state"] in ("planned", "prep"):
                    if j.get("spare"):
                        self.state[j["spare"]] = "ground"
                    j["state"] = "cancelled"
            outs = [j["spare"] for j in self.jobs if j["state"] in ("out", "above") and not j.get("committed")]
            for j in self.jobs:
                if j["state"] in ("out", "above") and not j.get("committed"):
                    j["state"] = "cancelled"
            # east first: the lanes relay each other's radio, so a lane can leave only from the far end
            lanes = sorted([p for p in self.holder if p[0] == "surveyor"], key=lambda p: -p[1])
            relays = sorted([p for p in self.holder if p[0] == "relay"], key=lambda p: -p[1])
            self.recall_q = [("spare", n) for n in outs] + [("pos", p) for p in lanes + relays]
            if S["RECALL_BY_BATTERY"]:
                # T10-P-8: the drones with the least battery left first (each tick still tries
                # everyone in this order; the radio check refuses a lane that is another's link)
                def left(item):
                    n = item[1] if item[0] == "spare" else self.holder[item[1]]
                    return self.takeoff.get(n, 0.0)
                self.recall_q.sort(key=left)
            self.recall_next = t
        # T10-P-3: the recall was a serial queue (only its head tried, one grant every 4 s, the
        # lowest free fix only): ~40 s per drone, so the last holders flew up to 350 s past the
        # mission end (seed 4: 1,388 s sorties). Now every tick tries every drone still out, in
        # the queue's order (east first; the radio check itself keeps a lane that is another's
        # link), each straight home to a free PAD first (no lifts are left to block after the
        # end) and then to every free hold fix, within a budget of candidates per tick.
        budget = S["RECALL_BUDGET"]
        for item in list(self.recall_q):
            if budget <= 0:
                break
            kind, x = item
            if kind == "pos" and any(j["pos"] == x and j["state"] == "out" for j in self.jobs):
                continue                             # its reserved handover first
            n = x if kind == "spare" else self.holder[x]
            H = t + S["SNIP_S"]
            i_h = self.i(H)
            opts = [("pad", p) for p in sorted(self.free_pads(), key=lambda p: (abs(p[1]), p[0]))[:S["RECALL_PADS"]]]
            opts += [("fix", f) for f in self.free_fixes()[:S["RECALL_FIXES"]]]
            done = False
            for what, goal in opts:
                if budget <= 0:
                    break
                budget -= 1
                try:
                    if kind == "spare":
                        cand, t_arr = self.beside_home_track(n, H, goal)
                    else:
                        cand, t_arr = self.home_track(n, x, H, goal)
                except Exception as e:             # (T9's rider found no way home from here yet)
                    self.why[n] = f"no home ride: {e}"
                    continue
                if what == "pad":
                    cand, t_low, t_lm, t_max = self.descent_track(n, goal, goal, t_arr, base=cand)
                cand = self.fly(n, cand, i_h)
                if what == "pad":
                    t_low, t_lm, t_max = self.low_times(cand, self.i(t_arr), t_low, t_lm)
                    if not self.pad_ok(n, goal, t_low, t_max):
                        continue
                    t_end_check = t_max
                else:
                    t_end_check = t_arr
                if self.fence_ok(n, cand, i_h, self.i(t_end_check + 2)) and self.clear(n, cand, i_h, self.n) and \
                        self.radio_ok(n, cand, i_h, self.n, step=8):
                    self.commit(n, cand, i_h)
                    if what == "pad":
                        self.ops.append((goal, t_low, t_max, n))
                        self.state[n] = "descend"
                        self.land_pad = getattr(self, "land_pad", {})
                        self.land_pad[n] = goal
                        self.touch_t = getattr(self, "touch_t", {})
                        self.touch_t[n] = t_lm + 0.5 * (S["LAND_S"][0] + S["LAND_S"][1])
                    else:
                        self.fix_of[n] = goal
                        self.state[n] = "home"
                    if kind == "pos":
                        self.holder.pop(x)
                        self.pos_of.pop(n, None)
                    self.recall_q.remove(item)
                    self.metrics["grants_recall"] += 1
                    self.log(t, f"RECALL {n[-2:]} ({kind} {fmt(x) if kind == 'pos' else ''}) {what} {goal}")
                    done = True
                    break
            if not done:
                self.metrics["refused_recall"] += 1
                if self.v and int(t) % 20 == 0:
                    self.log(t, f"  (recall refused {n[-2:]}: {self.why.get(n)})")

    def log(self, t, s):
        self.events.append((round(t, 1), s))
        if self.v:
            print(f"{t:7.1f} {s}")

    # ------------------------------------------------------------------ the realised flight
    def run(self):
        """The conductor ticks every TICK_S; every tick it streams SNIP_S of each drone's track
        (lost with probability LOSS, late by LAT_S); each drone's follower flies the newest
        stream it holds at CTRL_HZ through the fake autopilot (vectorised copy of T6c's model,
        identical to 1e-13 m: vec_ap.test_vec_ap)."""
        from vec_ap import VecAutopilot
        fcfg = dict(self.cfg["fake_drone"])
        dt_ph = float(fcfg.get("physics_step_s", 0.02))
        dt_c = 1.0 / S["CTRL_HZ"]
        n_sub = int(round(dt_c / dt_ph))
        g = self.g
        t = S["START_AT"]
        N = len(self.names)
        idx = {n: k for k, n in enumerate(self.names)}
        ap = VecAutopilot(np.array([self.R[n][self.i(t)] for n in self.names]), fcfg)
        K = int(round(S["SNIP_S"] / g.dt)) + 1              # points per stream
        chunk = np.zeros((N, K, 3))
        c_i0 = np.zeros(N, int)
        for k, n in enumerate(self.names):
            c_i0[k] = self.i(t)
            chunk[k] = self.R[n][c_i0[k]:c_i0[k] + K]
        inbox = []                                           # (arrive_t, k, i0, chunk)
        landed = np.array([self.state[n] == "ground" for n in self.names])
        ap.active = ~landed
        land_mode = np.zeros(N, bool)
        hist = []
        t_stop = self.t_end + 1500
        tick_ms = []
        while t < t_stop:
            if abs(t - round(t)) < 1e-6:
                c0 = time.perf_counter()
                self.tick(t)
                tick_ms.append((time.perf_counter() - c0) * 1000)
                i_a, i_b = self.i(t), self.i(t + S["SNIP_S"])
                for n in self.names:
                    self.sent[n] = max(self.sent[n], i_b)
                    if self.rng.random() >= S["LOSS"]:
                        ch = self.R[n][i_a:i_a + K]
                        if len(ch) < K:
                            ch = np.vstack([ch, np.repeat(ch[-1:], K - len(ch), axis=0)])
                        inbox.append((t + self.rng.uniform(*S["LAT_S"]), idx[n], i_a, ch.copy()))
                if self.all_down(t):
                    break
            if inbox:
                keep = []
                for item in inbox:
                    if item[0] <= t:
                        _ta, k, i0, ch = item
                        if i0 >= c_i0[k]:
                            c_i0[k] = i0
                            chunk[k] = ch
                    else:
                        keep.append(item)
                inbox = keep
            # interpolate every drone's stream at t
            f = (t - (g.t0 + c_i0 * g.dt)) / g.dt
            kk = np.floor(f).astype(int)
            w = (f - kk)[:, None]
            rows = np.arange(N)
            past = kk >= K - 1
            kc = np.clip(kk, 0, K - 2)
            p0, p1 = chunk[rows, kc], chunk[rows, kc + 1]
            P = p0 * (1 - w) + p1 * w
            Vv = (p1 - p0) / g.dt
            k2 = np.clip(kc + 2, 0, K - 1)
            Aa = np.where(((kc + 2) < K)[:, None], (chunk[rows, k2] - 2 * p1 + p0) / (g.dt * g.dt), 0.0)
            P = np.where(past[:, None], chunk[:, -1], P)
            Vv = np.where(past[:, None], 0.0, Vv)
            Aa = np.where(past[:, None], 0.0, Aa)
            # lift-off: a landed drone whose stream climbs
            lift = landed & (P[:, 2] > 0.5)
            for k in np.nonzero(lift)[0]:
                n = self.names[k]
                if self.state[n] != "out":
                    # T10-P-5: a drone whose LAND finished before the track's nominal LAND (12-20 s
                    # vs 16 s) still holds stream points above the pad for a few seconds; that is
                    # not a lift-off (it took off again and flew a never-ending "sortie")
                    continue
                landed[k] = False
                ap.active[k] = True
                ap.p[k, 2] = 0.19
                self.sorties[n].append([t, None])
            # LAND: the stream has reached land_from on a descent
            for k in np.nonzero(~landed & ~land_mode)[0]:
                n = self.names[k]
                if self.state[n] == "descend" and P[k, 2] <= self.sc.land_from + 0.05 and ap.p[k, 2] < self.sc.land_from + 1.5:
                    land_mode[k] = True
                    ap.land(k, self.sc.land_from / self.rng.uniform(*S["LAND_S"]))
            fly = ~landed & ~land_mode
            if fly.any():
                ii = np.nonzero(fly)[0]
                ap.set_target(ii, P[ii], Vv[ii], Aa[ii, :2])
            for _ in range(n_sub):
                ap.step(dt_ph)
            for k in np.nonzero(land_mode & (ap.p[:, 2] <= 0.2))[0]:
                n = self.names[k]
                land_mode[k] = False
                landed[k] = True
                ap.active[k] = False
                ap.v[k] = 0.0
                ap.p[k, 2] = 0.0
                ap.land_rate[k] = np.nan
                if self.sorties[n] and self.sorties[n][-1][1] is None:
                    self.sorties[n][-1][1] = t
                self.on_landed(n, t)
                ap.target[k] = ap.p[k]
            hist.append(ap.p.copy())
            t = round(t + dt_c, 6)
        self.t_stop = t
        H = np.array(hist)
        self.hist = {n: H[:, k] for k, n in enumerate(self.names)}
        self.hist_t0 = S["START_AT"]
        self.metrics["tick_ms_max"] = round(max(tick_ms), 1)
        self.metrics["tick_ms_mean"] = round(sum(tick_ms) / len(tick_ms), 1)
        return self

    def run_fast(self):
        """Logic only: no follower, no fake autopilot; a drone lands at its planned touchdown.
        For quick work on the grants (the realised flight is run())."""
        t = S["START_AT"]
        tick_ms = []
        while t < min(self.t_end + 1400, S.get("STOP_AT", 1e9)):
            c0 = time.perf_counter()
            self.tick(t)
            tick_ms.append((time.perf_counter() - c0) * 1000)
            i_b = self.i(t + S["SNIP_S"])
            for n in self.names:
                self.sent[n] = max(self.sent[n], i_b)
            for n in self.names:
                if self.state[n] == "descend" and t >= getattr(self, "touch_t", {}).get(n, 1e9):
                    if self.sorties[n] and self.sorties[n][-1][1] is None:
                        self.sorties[n][-1][1] = t
                    self.on_landed(n, t)
                if self.state[n] == "out" and self.sorties[n] and self.sorties[n][-1][1] is not None:
                    pass
            for n in self.names:
                # a lift: the committed track leaves the ground now
                if self.state[n] in ("out",) and (not self.sorties[n] or self.sorties[n][-1][1] is not None) \
                        and self.R[n][self.i(t)][2] > 0.5:
                    self.sorties[n].append([t, None])
            if self.all_down(t):
                break
            t += 1.0
        self.t_stop = t
        self.metrics["tick_ms_max"] = round(max(tick_ms), 1)
        self.metrics["tick_ms_mean"] = round(sum(tick_ms) / len(tick_ms), 1)
        # "realised" = committed (for the checks)
        ts = S["START_AT"] + np.arange(0, self.t_stop - S["START_AT"], 0.1)
        idx = np.clip(np.round((ts - self.g.t0) / self.g.dt).astype(int), 0, self.n - 1)
        self.hist = {n: self.R[n][idx] for n in self.names}
        self.hist_t0 = S["START_AT"]
        return self

    def on_landed(self, n, t):
        pad = self.land_pad.get(n)
        self.pads[n] = pad
        self.state[n] = "ground"
        self.ready_t[n] = t + self.sc.swap_s
        self.R[n][self.i(t + S["SNIP_S"]) + 1:] = (pad[0], pad[1], 0.0)
        self._B = None
        if n not in self.spares:
            self.spares.append(n)
        self.log(t, f"LANDED {n[-2:]} on {pad}")

    def all_down(self, t):
        if t < self.t_end or not hasattr(self, "recall_q") or self.recall_q:
            return False
        return all(self.state[n] in ("ground", "prep") for n in self.names)

    # ------------------------------------------------------------------ the checks on the realised flight
    def evaluate(self):
        names = self.names
        H = np.stack([self.hist[n] for n in names], axis=1)      # (T, N, 3) at 10 Hz
        T = H.shape[0]
        ts = self.hist_t0 + np.arange(T) / S["CTRL_HZ"]
        air = H[:, :, 2] > 0.5
        sel = slice(0, T, 2)
        Hs, airs, tss = H[sel], air[sel], ts[sel]
        worst, breaches, where = math.inf, 0, None
        for a in range(len(names)):
            d = np.linalg.norm(Hs[:, a + 1:] - Hs[:, a:a + 1], axis=2)
            ok = airs[:, a:a + 1] & airs[:, a + 1:]
            d = np.where(ok, d, np.inf)
            if d.size:
                k = int(np.argmin(d)); ti, b = divmod(k, d.shape[1])
                if d[ti, b] < worst:
                    worst = float(d[ti, b]); where = (names[a][-2:], names[a + 1 + b][-2:], round(float(tss[ti]), 1),
                                                       [round(float(c), 1) for c in Hs[ti, a]])
                breaches += int((d < self.rsafe).sum())
        # radio (realised): every airborne drone joined to the GCS by <= HOP_M hops
        cut, cut_ex = 0, None
        for ti in range(0, T, 10):
            idx = np.nonzero(air[ti])[0]
            if not len(idx):
                continue
            P = np.vstack([self.gcs, H[ti, idx]])
            D = np.linalg.norm(P[:, None] - P[None, :], axis=2) <= S["HOP_M"]
            r = D[0].copy()
            while True:
                r2 = r | D[r].any(axis=0)
                if r2.sum() == r.sum():
                    break
                r = r2
            if not r.all():
                cut += 1
                if cut_ex is None:
                    cut_ex = (round(float(ts[ti])), [names[idx[k - 1]][-2:] for k in range(1, len(P)) if not r[k]])
        # geofence (realised)
        f = self.plan.fence
        fence_out, fence_worst = 0, 0.0
        for a, n in enumerate(names):
            for ti in range(0, T, 10):
                x, y, z = H[ti, a]
                if z > 0.5:
                    dpt = f.depth(x, y)
                    if dpt < 0:
                        fence_out += 1
                        fence_worst = min(fence_worst, dpt)
        # tracking error (realised vs committed)
        err = 0.0
        for a, n in enumerate(names):
            idx = np.clip(np.round((ts - self.g.t0) / self.g.dt).astype(int), 0, self.n - 1)
            e = np.linalg.norm(H[:, a] - self.R[n][idx], axis=1)
            e = np.where(air[:, a] & (self.R[n][idx][:, 2] > 3.5), e, 0)
            err = max(err, float(np.percentile(e, 99.9)))
        # battery: every flight from take-off to touchdown
        cap = self.sc.cap_s
        longest, over = 0.0, []
        for n in names:
            for (a_, b_) in self.sorties[n]:
                L = (b_ if b_ is not None else self.t_stop) - a_
                longest = max(longest, L)
                if L > cap - self.sc.reserve_s:
                    over.append((n[-2:], round(L), round(a_), None if b_ is None else round(b_)))
        # coverage: every lane place has its holder within 3 m from START to END
        cov_miss, cov_gap = 0, 0
        for lane in sorted(self.plan.lane_x):
            run = 0
            P = self.places[("surveyor", lane)]
            for ti in range(0, T, 10):
                tt = ts[ti]
                if not (self.t_start <= tt <= self.t_end):
                    continue
                pl = P[self.i(tt)]
                dxy = np.linalg.norm(H[ti, :, :2] - pl[:2], axis=1)
                okz = (H[ti, :, 2] > 15) & (H[ti, :, 2] < 50)
                if not np.any((dxy < 5.0) & okz):
                    cov_miss += 1
                    run += 1
                    cov_gap = max(cov_gap, run)
                else:
                    run = 0
        # are the committed tracks flyable? (speed between 0.5 s samples; > 11 m/s = a jump in the reference)
        jumps, vmax, amax_t = 0, 0.0, 0.0
        i0, i1 = self.i(S["START_AT"]), self.i(self.t_stop)
        for n in names:
            R = self.R[n][i0:i1]
            v = np.linalg.norm(np.diff(R[:, :2], axis=0), axis=1) / self.g.dt
            air = (R[1:, 2] > 0.5) & (R[:-1, 2] > 0.5)
            v = np.where(air, v, 0)
            vmax = max(vmax, float(v.max()))
            jumps += int((v > 11.0).sum())
            acc = np.linalg.norm(np.diff(R[:, :2], 2, axis=0), axis=1) / self.g.dt ** 2
            air2 = air[1:] & air[:-1]
            amax_t = max(amax_t, float(np.where(air2, acc, 0).max()) if len(acc) else 0.0)
        done = [j for j in self.jobs if j["state"] == "done"]
        # late or missing handovers, with why (T10 B0 item 2: lateness -> battery)
        late = []
        for j in self.jobs:
            dl = j.get("deadline")
            hd = j.get("H_done")
            if dl is None or (hd is not None and hd <= dl):
                continue
            top = lambda d: sorted((d or {}).items(), key=lambda kv: -kv[1])[:3]
            late.append(dict(pos=fmt(j["pos"]), state=j["state"], deadline=round(dl), H0=round(j.get("H0") or 0),
                             H=round(j["H"]), H_done=hd and round(hd), prep=j.get("prep_t"), lift=j.get("lift"),
                             wait_spare=j.get("wait_spare", 0), lift_ref=top(j.get("refusals")),
                             ho_ref=top(j.get("ho_refusals"))))
        return dict(min_sep_m=round(worst, 2), min_sep_where=where, breach_samples=breaches,
                    radio_cut_samples=cut, radio_cut_first=cut_ex, fence_out_samples=fence_out,
                    fence_worst_m=round(fence_worst, 2), tracking_err_p999_m=round(err, 2),
                    track_vmax_mps=round(vmax, 1), track_jump_samples=jumps,
                    longest_sortie_s=round(longest), over_cap=over, coverage_miss_s=cov_miss,
                    coverage_gap_max_s=cov_gap, track_amax_mps2=round(amax_t, 1),
                    handovers_done=len(done), jobs=len(self.jobs), end_all_down_s=round(self.t_stop), late_jobs=late,
                    **self.metrics)

def base_takeoff(data, n):
    return data.get("takeoff", {}).get(n, 0.0)


def pos_of(s):
    return ("relay" if s[0].upper() == "R" else "surveyor", int(s[1:]))


def fmt(p):
    return ("R" if p[0] == "relay" else "S") + str(p[1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--jobs", default="live", choices=["d56", "edf", "live"])
    ap.add_argument("--loss", type=float, default=None)
    ap.add_argument("--margin", type=float, default=None)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("-v", action="store_true")
    ap.add_argument("--fast", action="store_true", help="logic only (no fake autopilot)")
    a = ap.parse_args()
    if a.loss is not None:
        S["LOSS"] = a.loss
    if a.margin is not None:
        S["MARGIN_M"] = a.margin
    for kv in a.set:
        k, v = kv.split("=", 1)
        S[k] = json.loads(v)
    t0 = time.time()
    c = Conductor(a.repo, seed=a.seed, jobs_mode=a.jobs, verbose=a.v)
    c.run_fast() if a.fast else c.run()
    m = c.evaluate()
    m["wall_s"] = round(time.time() - t0, 1)
    m["seed"] = a.seed
    print(json.dumps(m, default=str))
    return c


if __name__ == "__main__":
    main()
