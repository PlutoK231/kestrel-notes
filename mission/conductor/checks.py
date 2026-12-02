"""
checks.py - the ONE check of the conductor (design R4; T10 part A item 2).

Every grant asks the same question through Checker.ok(): "if this drone flies this candidate
track, is everything still fine?" - and gets the same answer verify() would give on the same
tracks, because the pieces are the same:

    separation  3D distance >= R_SAFE + margin to every other committed track, at every grid
                step where both are airborne
    fence       every airborne point >= fence_margin_m inside the D55 V
    radio       every airborne drone joined to the GCS by hops <= hop_margin x R_COMM
    pads        a low window on a pad does not overlap another on a pad < pad_sep_m away (D51)
    flyable     speed between two track points within what a drone can fly (design L9)

The functions at the top are pure (arrays in, verdict out); check_all() gives the whole-plan
verdict on any set of tracks (used by the WATCH and by the test against SwapPlanner.full_check).
"""
import math

import numpy as np


# ---------------------------------------------------------------------- pure pieces
def pair_min(A, air):
    """A (T, N, 3), air (T, N) bool. The closest airborne pair: (distance, i, j, t index) or
    (inf, None, None, None)."""
    T, N, _ = A.shape
    best = (math.inf, None, None, None)
    for i in range(N - 1):
        d = np.linalg.norm(A[:, i + 1:] - A[:, i:i + 1], axis=2)
        d = np.where(air[:, i:i + 1] & air[:, i + 1:], d, np.inf)
        if d.size:
            k = int(np.argmin(d))
            ti, j = divmod(k, d.shape[1])
            if d[ti, j] < best[0]:
                best = (float(d[ti, j]), i, i + 1 + j, ti)
    return best


def one_min(A, Aair, B, Bair, extra=None):
    """A (T, 3) one candidate, B (k, T, 3) the others. Closest approach while both airborne:
    (distance, other index, t index). `extra` (k,) is added to the others' size (keep-out tubes),
    i.e. taken off the distance."""
    if not len(B) or not Aair.any():
        return math.inf, None, None
    d = np.sqrt(((B - A[None]) ** 2).sum(axis=2))
    if extra is not None:
        d = d - extra[:, None]
    d = np.where(Aair[None, :] & Bair, d, np.inf)
    k = int(np.argmin(d))
    j, ti = divmod(k, d.shape[1])
    return float(d[j, ti]), j, ti


def radio_miss(P, air, gcs, hop_m):
    """P (N, T, 3), air (N, T). (T, N) bool: True where an airborne drone is NOT joined to the
    GCS by hops <= hop_m (through other airborne drones)."""
    N, T, _ = P.shape
    if T == 0 or not air.any():
        return np.zeros((T, N), bool)
    G = np.broadcast_to(np.asarray(gcs, float), (1, T, 3))
    Q = np.concatenate([G, P], axis=0).transpose(1, 0, 2)              # (T, N+1, 3)
    # squared distances of all pairs by one matrix product (much cheaper than the differences)
    sq = (Q * Q).sum(axis=2)
    D = (sq[:, :, None] + sq[:, None, :] - 2.0 * np.matmul(Q, Q.transpose(0, 2, 1))) <= hop_m * hop_m
    alive = np.concatenate([np.ones((T, 1), bool), air.T], axis=1)       # (T, N+1)
    D &= alive[:, :, None] & alive[:, None, :]
    r = np.zeros_like(alive)
    r[:, 0] = True
    while True:
        r2 = r | (D & r[:, :, None]).any(axis=1)
        if (r2 == r).all():
            break
        r = r2
    return (alive & ~r)[:, 1:]


def radio_cut(P, air, gcs, hop_m):
    """As radio_miss; returns the first (t index, [drone indices cut off]) or None."""
    miss = radio_miss(P, air, gcs, hop_m)
    if not miss.any():
        return None
    ti = int(np.nonzero(miss.any(axis=1))[0][0])
    return ti, [int(k) for k in np.nonzero(miss[ti])[0]]


def first_unflyable(A, dt, v_max, vz_max, air_z):
    """A (T, 3). The first step whose horizontal or vertical speed (difference of two track
    points, both airborne) is more than a drone may be asked to fly: (t index, m/s, "h"|"v"),
    or None."""
    if len(A) < 2:
        return None
    d = np.diff(A, axis=0) / dt
    air = (A[1:, 2] > air_z) & (A[:-1, 2] > air_z)
    vh = np.where(air, np.hypot(d[:, 0], d[:, 1]), 0.0)
    vz = np.where(air, np.abs(d[:, 2]), 0.0)
    bad = np.nonzero((vh > v_max + 1e-6) | (vz > vz_max + 1e-6))[0]
    if not len(bad):
        return None
    k = int(bad[0])
    return (k, float(vh[k]), "h") if vh[k] > v_max + 1e-6 else (k, float(vz[k]), "v")


def smooth_jumps(A, i_a, i_b, dt, v_max, v_chord, air_z, end_moving_ok=True):
    """Design L9: T9's builders stitch their pieces (corridor leg, ride, trail) with jumps of up
    to 63 m/s for one step. Repair, in place, every horizontal jump in A[i_a:i_b]: the track
    points around the jump are replaced by the straight chord between two points far enough
    apart in time to fly it at v_chord (the window grows forward first - never before i_a, which
    was already streamed). The repaired track is then checked like any other. Returns the number
    of jumps repaired, or -1 if one could not be (the grant is refused)."""
    n_fixed = 0
    i_b = min(i_b, len(A))
    for _ in range(50):
        seg = A[i_a:i_b]
        if len(seg) < 2:
            return n_fixed
        d = np.diff(seg[:, :2], axis=0)
        air = (seg[1:, 2] > air_z) & (seg[:-1, 2] > air_z)
        vh = np.where(air, np.hypot(d[:, 0], d[:, 1]) / dt, 0.0)
        bad = np.nonzero(vh > v_max + 1e-6)[0]
        if not len(bad):
            return n_fixed
        k = i_a + int(bad[0])                 # the jump is between k and k + 1
        a, b = k, k + 1
        ok = False
        for _grow in range(400):
            if math.hypot(*(A[b, :2] - A[a, :2])) <= v_chord * (b - a) * dt:
                ok = True
                break
            if b < len(A) - 1:
                b += 1                         # forward first: the drone arrives a little later
            if a > i_a and math.hypot(*(A[b, :2] - A[a, :2])) > v_chord * (b - a) * dt:
                a -= 1
            if b >= len(A) - 1 and a <= i_a:
                break
        if not ok:
            return -1
        w = np.linspace(0.0, 1.0, b - a + 1)[:, None]
        A[a:b + 1, :2] = A[a, :2] * (1 - w) + A[b, :2] * w       # (heights stay the builder's)
        n_fixed += 1
    return -1


def check_all(A, air_z, sep_m, gcs, hop_m, radio_step=1, inside=None):
    """The whole-plan verdict on any set of tracks A (T, N, 3): what SwapPlanner.full_check
    reports for separation and radio (same sampling, same limits), plus the fence if `inside`
    (a function (X, Y) -> bool array) is given. Used by the WATCH and by the unit test that
    compares it with full_check on the same tracks."""
    air = (A[:, :, 2] > air_z) & ~np.isnan(A[:, :, 2])
    dmin, i, j, ti = pair_min(np.nan_to_num(A), air)
    out = {"separation": {"pass": dmin >= sep_m, "min_m": dmin, "where": (i, j, ti)}}
    P = np.nan_to_num(A[::radio_step]).transpose(1, 0, 2)
    cut = radio_cut(P, air[::radio_step].T, gcs, hop_m)
    out["radio"] = {"pass": cut is None, "first_cut": None if cut is None else (cut[0] * radio_step, cut[1])}
    if inside is not None:
        ok = inside(np.nan_to_num(A[:, :, 0]), np.nan_to_num(A[:, :, 1])) | ~air
        out["geofence"] = {"pass": bool(ok.all()), "out_samples": int((~ok).sum())}
    return out


def pad_clash(ops, name, pad, a, b, sep_m):
    """ops: [(pad, t_from, t_to, name)] the booked low windows. The first booked window of
    another drone that overlaps [a, b] on a pad closer than sep_m to `pad` (D51), or None."""
    for (p, x, y, m) in ops:
        if m != name and x < b and a < y and math.dist(p, pad) < sep_m - 1e-9:
            return (p, x, y, m)
    return None


# ---------------------------------------------------------------------- the conductor's checker
class Checker:
    """The check bound to the conductor's committed tracks. One instance per conductor."""

    def __init__(self, geo, names, sep_m, air_z, hop_m, pad_sep_m):
        c = geo.c
        self.geo, self.names = geo, list(names)
        self.idx = {n: k for k, n in enumerate(self.names)}
        self.sep_m, self.air_z, self.hop_m, self.pad_sep_m = float(sep_m), float(air_z), float(hop_m), float(pad_sep_m)
        self.fence_margin = float(c["fence_margin_m"])
        self.v_max, self.vz_max = float(c["v_max_mps"]), float(c["vz_max_mps"])
        self.radio_step = max(1, int(round(float(c["radio_step_s"]) / geo.g.dt)))
        self.dt = geo.g.dt
        self.back = int(round(float(c.get("shape_window_s", 0.0)) / geo.g.dt))    # (how far back a smoothed track can differ)
        self.B = None                        # (N, n, 3) all committed tracks; set by the conductor
        self._base = None
        self.Bair = None
        self.tube = np.zeros(len(self.names))    # extra keep-out radius of silent drones (design 6)
        self.refusals = {}                   # reason -> count (every refusal is counted, R5)
        self.ghosts = {}                     # name -> (old track, i_a, i_b): the sent part an OVERRIDE replaced,
                                             # still possible until the drone confirms (override.py)

    def load(self, R):
        """R: {name: (n, 3)} the committed tracks (called after every commit)."""
        self.B = np.stack([R[m] for m in self.names], axis=0)
        self.Bair = self.B[:, :, 2] > self.air_z
        self._base = None                    # (the radio state of the committed tracks: found when asked)

    def base_miss(self, step):
        """(T', N) who is cut off on the committed tracks, every `step` grid steps from 0; found
        once per commit and kept (T10 Review 1: tick time)."""
        if self._base is None:
            self._base = {}
        if step not in self._base:
            ii = np.arange(0, self.geo.n, step)
            self._base[step] = radio_miss(self.B[:, ii], self.Bair[:, ii], self.geo.gcs, self.hop_m)
        return self._base[step]

    def ok(self, name, cand, i_a, i_b, radio=True, ignore=(), also=None, fence=True, flyable=True,
           radio_step=None, join=True):
        """Would `name` flying `cand` over grid steps [i_a, i_b) be fine against everything
        committed? `also` = {other name: its candidate} checked together with it (a HANDOVER
        changes two drones at once): the others are taken at their candidates.
        join=False: the step from i_a - 1 to i_a is not tested for speed (a re-timed future
        starts where the drone IS, not where its old track said).
        Returns (True, None) or (False, reason) where reason starts with the check's name
        ("sep", "fence", "radio", "fly")."""
        ts = self.geo.ts
        i_b = min(i_b, self.geo.n)
        if i_b <= i_a:
            return True, None
        # a smoothed candidate (Grants.shape) may differ from the committed track a little
        # before i_a: the check starts where it first differs
        lo = max(0, i_a - self.back)
        if lo < i_a:
            d = np.nonzero(np.abs(cand[lo:i_a] - self.B[self.idx[name], lo:i_a]).max(axis=1) > 1e-9)[0]
            if len(d):
                i_a = lo + int(d[0])
        A = cand[i_a:i_b]
        Aair = A[:, 2] > self.air_z
        if flyable:
            i_f = max(0, i_a - 1) if join else i_a
            bad = first_unflyable(cand[i_f:i_b], self.dt, self.v_max, self.vz_max, self.air_z)
            if bad:
                return False, f"fly {bad[1]:.1f} m/s ({bad[2]}) at {ts[i_f + bad[0]]:.0f}"
        if fence:
            okf = self.geo.inside_v(A[:, 0], A[:, 1], self.fence_margin) | ~Aair
            if not okf.all():
                k = i_a + int(np.nonzero(~okf)[0][0])
                return False, f"fence at {ts[k]:.0f} ({cand[k, 0]:.0f},{cand[k, 1]:.0f})"
        also = also or {}
        skip = {name, *ignore}
        rows = [k for k, m in enumerate(self.names) if m not in skip and (m in also or self.Bair[k, i_a:i_b].any())]
        if rows and Aair.any():
            Bs = np.stack([(also[self.names[k]][i_a:i_b] if self.names[k] in also else self.B[k, i_a:i_b])
                           for k in rows], axis=0)
            d, j, ti = one_min(A, Aair, Bs, Bs[:, :, 2] > self.air_z, self.tube[rows])
            if d < self.sep_m:
                return False, f"sep {d:.1f} m with {self.names[rows[j]]} at {ts[i_a + ti]:.0f}"
        for m, (g, ga, gb) in self.ghosts.items():   # (an overridden drone may still fly its old track)
            a2, b2 = max(i_a, ga), min(i_b, gb)
            if m in skip or b2 <= a2 or not Aair.any():
                continue
            G = g[a2:b2]
            dd = np.linalg.norm(cand[a2:b2] - G, axis=1)
            dd = np.where((cand[a2:b2, 2] > self.air_z) & (G[:, 2] > self.air_z), dd, np.inf)
            if len(dd) and dd.min() < self.sep_m:
                return False, f"sep {dd.min():.1f} m with {m} at {ts[a2 + int(dd.argmin())]:.0f} (its old track)"
        if radio:
            step = radio_step or self.radio_step
            ii = np.arange(-(-i_a // step) * step, i_b, step)      # (on the grid's own multiples of step)
            P = self.B[:, ii].copy()
            P[self.idx[name]] = cand[ii]
            for m, c2 in also.items():
                P[self.idx[m]] = c2[ii]
            miss = radio_miss(P, P[:, :, 2] > self.air_z, self.geo.gcs, self.hop_m)
            if miss.any():
                # the grant is to blame only for a cut it MAKES: the drone itself (or one flown
                # with it) cut off, or anyone cut off who is not already cut off without it (a wait
                # beside that is not certified yet may be out of radio further ahead: that is its
                # own R6 business, not this grant's)
                own = [self.idx[name]] + [self.idx[m] for m in also]
                base = self.base_miss(step)[ii // step]
                new = miss & ~base
                new[:, own] = miss[:, own]
                if new.any():
                    ti = int(np.nonzero(new.any(axis=1))[0][0])
                    who = ",".join(self.names[k][-2:] for k in np.nonzero(new[ti])[0][:3])
                    return False, f"radio cut at {ts[ii[ti]]:.0f} ({who})"
        return True, None

    def pad_ok(self, ops, name, pad, a, b):
        hit = pad_clash(ops, name, pad, a, b, self.pad_sep_m)
        return (True, None) if hit is None else (False, f"pad clash with {hit[3]}")

    def count(self, grant, reason):
        """Count a refusal by grant and reason kind (R5: every refusal is reported)."""
        kind = (reason or "?").split(" ")[0]
        key = f"{grant}:{kind}"
        self.refusals[key] = self.refusals.get(key, 0) + 1
