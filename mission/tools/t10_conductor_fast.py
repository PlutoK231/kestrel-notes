#!/usr/bin/env python3
"""
t10_conductor_fast.py - Dev 1's quick LOGIC-ONLY run of the conductor (mission/conductor/).

Not the dry-run harness (that is Dev 2's mission/tools/t10_dry_run.py with the follower, the
radio model and the fake autopilot). Here every drone is exactly on its committed track: the
tool only plays what the conductor would hear (heartbeats with the position on the track, READY
some seconds after the ARM flag, touchdown some seconds after the LAND flag) and then checks the
committed tracks with the same measures as the prototype's evaluate(). It shows whether the
grants, the commit rule and the job layer work, in about a minute per seed.

    python -m mission.tools.t10_conductor_fast --seed 4 [-v] [--set conductor.slack_s=180 ...]
                                               [--start-after 30] [--stop-at T]
Prints one JSON line. Starts with the formation on its places (the launch is T7r2's, unchanged).
"""
import argparse
import json
import math
import random
import time

import numpy as np

from mission.conductor import Conductor
from mission.conductor.geometry import build_planner
from mission.run import apply_overrides
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import kit_manifest


def make(sets=(), verbose=False):
    cfg = load_config()
    apply_overrides(cfg, list(sets))
    params = load_params(cfg["params_file"])
    man = kit_manifest(24)
    sp, spares, cfg = build_planner(cfg, params, man)
    log = (lambda t, s: print(f"{t:7.1f} {s}", flush=True)) if verbose else None
    return Conductor(sp, spares, cfg, params, man, log=log)


def run(c, seed=1, start_at=None, stop_at=None, prep_s=(8.0, 16.0), land_s=(12.0, 20.0)):
    """Tick the conductor every second with perfect followers. Returns the tick times (ms)."""
    rng = random.Random(seed)
    t = float(start_at if start_at is not None else math.ceil(c.t_start) + 30.0)
    c.run_t0 = t
    ready_at, touch_at, tick_ms = {}, {}, []
    tracks = {}
    while t < (stop_at or c.t_end + 1500.0):
        hb = {}
        for n in c.names:
            st = c.state[n]
            h = {"t": t, "pos": tuple(c.R[n][c.i(t)])}
            msg = tracks.get(n)
            if st == "prep":
                if msg and msg["arm"]:
                    ready_at.setdefault(n, t + rng.uniform(*prep_s))
                h["ready"] = t >= ready_at.get(n, math.inf)
            else:
                ready_at.pop(n, None)
            if st == "descend":
                if t >= c.land_t[n]:
                    touch_at.setdefault(n, c.land_t[n] + rng.uniform(*land_s))
                h["landed"] = t >= touch_at.get(n, math.inf)
            else:
                touch_at.pop(n, None)
            hb[n] = h
        c0 = time.perf_counter()
        tracks = c.tick(t, hb)
        tick_ms.append((time.perf_counter() - c0) * 1000.0)
        if c.all_down(t):
            break
        t += 1.0
    c.run_t1 = t
    return tick_ms


def evaluate(c):
    """The prototype's measures, on the committed tracks between the run's first and last tick."""
    i0, i1 = c.i(c.run_t0), c.i(c.run_t1)
    names = c.names
    A = np.stack([c.R[n][i0:i1] for n in names], axis=1)            # (T, N, 3)
    air = A[:, :, 2] > c.chk.air_z
    from mission.conductor.checks import pair_min, radio_cut
    d, a, b, ti = pair_min(A, air)
    breaches = 0
    for k in range(len(names) - 1):
        dd = np.linalg.norm(A[:, k + 1:] - A[:, k:k + 1], axis=2)
        breaches += int((np.where(air[:, k:k + 1] & air[:, k + 1:], dd, np.inf) < float(c.params["R_SAFE"])).sum())
    P = A[::2].transpose(1, 0, 2)
    Pair = air[::2].T
    cuts, cut_list = 0, []
    G = c.geo.gcs
    for s in range(P.shape[1]):
        rc = radio_cut(P[:, s:s + 1], Pair[:, s:s + 1], G, c.chk.hop_m)
        if rc is not None:
            cuts += 1
            who = [f"{names[k][-2:]}:{c.R[names[k]][i0 + 2 * s].round(0).tolist()}" for k in rc[1]]
            if not cut_list or c.ts[i0 + 2 * s] - cut_list[-1][0] > 5:
                cut_list.append((float(c.ts[i0 + 2 * s]), who))
    fence = c.plan.fence
    out_n, worst = 0, 0.0
    ok = c.geo.inside_v(A[:, :, 0], A[:, :, 1], 0.0) | ~air
    for (s, k) in zip(*np.nonzero(~ok)):
        dp = fence.depth(float(A[s, k, 0]), float(A[s, k, 1]))
        if dp < 0:
            out_n += 1
            worst = min(worst, dp)
    limit = c.sc.cap_s - c.sc.reserve_s
    longest, over = 0.0, []
    for n in names:
        for (t_a, t_b) in c.sorties[n]:
            L = (t_b if t_b is not None else c.run_t1) - t_a
            longest = max(longest, L)
            if L > limit:
                over.append((n[-2:], round(L)))
    # coverage: every lane's place has a drone within 5 m (at work height) from START to the end
    gaps = {}
    for pos in c.geo.positions():
        if pos[0] != "surveyor":
            continue
        Pl = c.geo.place(pos)[i0:i1]
        near = (np.linalg.norm(A[:, :, :2] - Pl[:, None, :2], axis=2) < 5.0) & (A[:, :, 2] > 15) & (A[:, :, 2] < 50)
        miss = ~near.any(axis=1) & (c.ts[i0:i1] <= c.t_end)
        run_len = best = 0
        for m in miss:
            run_len = run_len + 1 if m else 0
            best = max(best, run_len)
        gaps[pos[1]] = best * c.g.dt
    v = np.linalg.norm(np.diff(A[:, :, :2], axis=0), axis=2) / c.g.dt
    v = np.where(air[1:] & air[:-1], v, 0.0)
    return dict(min_sep_m=round(d, 2), min_sep_where=None if a is None else (names[a][-2:], names[b][-2:], float(c.ts[i0 + ti])),
                breach_samples=breaches, radio_cut_samples=cuts, radio_cut_list=cut_list[:6], fence_out_samples=out_n, fence_worst_m=round(worst, 2),
                longest_sortie_s=round(longest), sortie_limit_s=round(limit), over_limit=over,
                lane_gap_max_s=max(gaps.values()), track_vmax_mps=round(float(v.max()), 1),
                track_jump_samples=int((v > 11.0).sum()), end_all_down_s=round(c.run_t1),
                all_down=c.all_down(c.run_t1), not_down={n[-2:]: (c.state[n], c.fix_of.get(n)) for n in names if c.state[n] not in ('ground', 'prep')},
                recall_left=[str(x) for x in (c.recall_q or [])][:5], **c.report())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--start-at", type=float, default=None)
    ap.add_argument("--stop-at", type=float, default=None)
    ap.add_argument("-v", action="store_true")
    a = ap.parse_args()
    t0 = time.time()
    c = make(a.set, a.v)
    ms = run(c, a.seed, a.start_at, a.stop_at)
    m = evaluate(c)
    m.update(seed=a.seed, tick_ms_mean=round(sum(ms) / len(ms), 1), tick_ms_max=round(max(ms), 1),
             tick_ms_p99=round(float(np.percentile(ms, 99)), 1), wall_s=round(time.time() - t0, 1))
    print(json.dumps(m, default=str))
    return c


if __name__ == "__main__":
    main()
