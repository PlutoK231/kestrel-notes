#!/usr/bin/env python3
"""
t9_rhythm.py - D64 d / T9 Review 9 item 4: the fixed-rhythm timetable through the real planner.

For every (rhythm G, start t1, rotation spares) of the grid: SwapPlanner.schedule_rhythm - one
handover every G s, the 13 positions in the fixed order (by first deadline), first-ready spare, each
handover placed by the planner's own try_job with every check (real geometry, measured timings: 5 m/s
climbs, 90 s swap) and allowed to move by swaps.rhythm_shifts_s; then full_check(); a complete plan
that passes is saved (ok_<spares>_<G>_<t1>.json, the search's format) and rebuilt independently
(verify_saved). rhythm.tsv: one row per attempt with the first failure (which check, where).

    bash tools/t9loop/py.sh mission/tools/t9_rhythm.py --out runs/swap_plans/rhythm_a \
        --G 48 50 52 54 56 --t1 420-560:10 --spares 7-11 --procs 10 --margin 4 \
        --set geofence.v.edge_half_width_m=120 --set "swaps.relay_side_angles_deg=[0,35,60,90,-35,-60,-90,180]"
"""
import argparse
import json
import os
import sys
import time
from multiprocessing import get_context

from mission.run import apply_overrides
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import kit_manifest


def _range(spec, cast=float):
    """'420-560:10' -> 420, 430, ... 560; '7-11' -> 7..11; '52' -> [52]."""
    out = []
    for part in spec:
        a, _, step = str(part).partition(":")
        lo, _, hi = a.partition("-")
        if hi:
            st = cast(step) if step else cast(1)
            v = cast(lo)
            while v <= cast(hi) + 1e-9:
                out.append(v)
                v += st
        else:
            out.append(cast(lo))
    return out


def _one(args):
    cfg, params, man, n_sp, G, t1, out, shift_frac, shift_step = args
    if shift_frac:
        # T9-145: the local shift as a share of the beat (0.5 = any time between its neighbours'
        # beats), nearest to the beat first
        top = int(shift_frac * G / shift_step + 1e-9)
        shifts = [0.0] + [sg * i * shift_step for i in range(1, top + 1) for sg in (1, -1)]
        cfg = dict(cfg, swaps=dict(cfg["swaps"], rhythm_shifts_s=shifts))
    from mission.swap_plan import _attempt_rhythm, end_plan_record, verify_saved
    t = time.time()
    try:
        ok, _n, _g, _t1, why, data = _attempt_rhythm((cfg, params, man, 0.0, n_sp, G, t1))
    except Exception as exc:
        return {"spares": n_sp, "G": G, "t1": t1, "ok": False, "jobs": 0, "why": f"error: {exc}"[:200],
                "s": round(time.time() - t)}
    row = {"spares": n_sp, "G": G, "t1": t1, "ok": bool(ok), "jobs": len(data["jobs"]),
           "why": why if isinstance(why, str) else "checks fail: " + ",".join(why), "s": round(time.time() - t)}
    rh = data.get("rhythm", {})
    row["why"] = f"[waited {rh.get('deferred', 0)}, empty beats {rh.get('empty', 0)}] " + row["why"]
    if data.get("checks") and not data.get("partial"):
        row["min_sep_m"] = data["checks"].get("separation", {}).get("min_m")
        row["pad_use"] = data["checks"].get("pad_use", {}).get("max")
    if ok:
        sw = cfg["swaps"]
        data.update(n_spares=n_sp, gap_s=G, seed=0, tried=[], sep_margin_m=float(sw.get("sep_margin_m", 3.0)),
                    ride_slack_s=float(sw.get("ride_slack_s", 0.0)),
                    home_extra_s=float((sw.get("timing") or {}).get("home_extra_s", 0.0)),
                    column_ops=bool((sw.get("timing") or {}).get("column_ops", False)),
                    swap_s=float(sw.get("swap_s") or cfg["mission"]["swap_s"]),
                    climb_mps=float(sw.get("climb_mps") or cfg["mission"]["climb_mps"]),
                    takeoff_overhead_s=sw.get("takeoff_overhead_s"), end_plan=end_plan_record(cfg))
        path = os.path.join(out, f"ok_{n_sp}_{int(G)}_{int(t1)}.json")
        json.dump(data, open(path, "w"), indent=1, default=str)
        try:
            ver = verify_saved(json.load(open(path)), cfg, params, man)
        except Exception as exc:
            ver = {"rebuild": {"pass": False, "error": str(exc)[:200]}}
        row["verify"] = all(v.get("pass") for v in ver.values())
        row["verify_min_sep_m"] = ver.get("separation", {}).get("min_m")
        data["verify"] = ver
        json.dump(data, open(path, "w"), indent=1, default=str)
        row["file"] = path
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--G", nargs="+", default=["52"])
    ap.add_argument("--t1", nargs="+", default=["460"])
    ap.add_argument("--spares", nargs="+", default=["7"])
    ap.add_argument("--margin", type=float, default=None)
    ap.add_argument("--procs", type=int, default=8)
    ap.add_argument("--shift-frac", type=float, default=0.0,
                    help="T9-145: each handover may move by up to this share of G (0 = swaps.rhythm_shifts_s)")
    ap.add_argument("--shift-step", type=float, default=2.0, help="... in steps of this many seconds")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    a = ap.parse_args()
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    apply_overrides(cfg, a.set)
    if a.margin is not None:
        cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=a.margin)
    from mission.swaps import apply_inflight_layers
    apply_inflight_layers(cfg)
    params = load_params(cfg["params_file"])
    man = kit_manifest(24)
    os.makedirs(a.out, exist_ok=True)
    json.dump({"argv": sys.argv, "swaps": cfg["swaps"], "geofence": cfg["geofence"]},
              open(os.path.join(a.out, "search_args.json"), "w"), indent=1, default=str)
    jobs = [(cfg, params, man, n, G, t1, a.out, a.shift_frac, a.shift_step) for n in _range(a.spares, int) for G in _range(a.G)
            for t1 in _range(a.t1)]
    tsv = open(os.path.join(a.out, "rhythm.tsv"), "a")
    n_ok, t = 0, time.time()
    with get_context("fork").Pool(a.procs) as pool:
        for row in pool.imap_unordered(_one, jobs):
            n_ok += bool(row.get("ok"))
            tsv.write("\t".join(str(row.get(k, "")) for k in ("spares", "G", "t1", "ok", "jobs", "min_sep_m", "pad_use",
                                                               "verify", "verify_min_sep_m", "s", "why")) + "\n")
            tsv.flush()
            print(f"[{time.time() - t:6.0f} s] {row['spares']} spares G {row['G']:.0f} t1 {row['t1']:.0f}: "
                  f"{'OK' if row.get('ok') else 'no'} jobs {row['jobs']} verify {row.get('verify')} | {str(row['why'])[:150]}",
                  flush=True)
    print(f"done: {n_ok} complete of {len(jobs)} in {time.time() - t:.0f} s")


if __name__ == "__main__":
    main()
