#!/usr/bin/env python3
"""
t9_search.py - T9 Rev 2: search for complete in-flight swap schedules, many at once.

Each variant (spares, handover gap, seed) is one planner attempt (mission/swap_plan.py _attempt)
in its own process. Every COMPLETE schedule that passes every planner check is rebuilt
independently (SwapPlanner.verify) and saved as JSON, ready for a dry run
(--set swaps.schedule_file=<file>). A table of every attempt goes to search.tsv.

    python3 -m mission.tools.t9_search --out runs/swap_plans/search_m6 --margin 6 \
        --spares 9 10 11 --gaps 40 45 50 --seeds 0-99 [--procs 26] [--set KEY=VALUE ...]

Pre-flight only (no simulator, no ground truth): the planner's own model.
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


def _seeds(spec):
    out = []
    for part in spec:
        a, _, b = str(part).partition("-")
        out += list(range(int(a), int(b) + 1)) if b else [int(a)]
    return out


def _one(args):
    """One attempt in a worker; a complete schedule is verified and saved."""
    cfg, params, man, n_sp, gap, seed, out = args
    from mission.swap_plan import _attempt, end_plan_record
    t = time.time()
    try:
        ok, n, g, s, why, data = _attempt((cfg, params, man, 0.0, n_sp, gap, seed))
    except Exception as exc:                       # a planner error is a result, not a crash
        return {"spares": n_sp, "gap": gap, "seed": seed, "ok": False, "why": f"error: {exc}"[:200],
                "jobs": 0, "s": round(time.time() - t)}
    row = {"spares": n_sp, "gap": gap, "seed": seed, "ok": bool(ok), "jobs": len(data["jobs"]),
           "why": why if isinstance(why, str) else "checks fail: " + ",".join(why), "s": round(time.time() - t)}
    if data.get("checks"):
        sep = data["checks"].get("separation", {})
        row["min_sep_m"] = sep.get("min_m")
        row["pad_use"] = data["checks"].get("pad_use", {}).get("max")
    if ok:
        # (T9-83: the margin it was planned with travels with it: the run uses the same)
        data.update(n_spares=n_sp, gap_s=gap, seed=seed, tried=[],
                    sep_margin_m=float(cfg["swaps"].get("sep_margin_m", 3.0)),
                    ride_slack_s=float(cfg["swaps"].get("ride_slack_s", 0.0)),     # (T9-111)
                    home_extra_s=float((cfg["swaps"].get("timing") or {}).get("home_extra_s", 0.0)),  # (timing feedback)
                    column_ops=bool((cfg["swaps"].get("timing") or {}).get("column_ops", False)),
                    swap_s=float(cfg["swaps"].get("swap_s") or cfg["mission"]["swap_s"]),     # (D64 b)
                    climb_mps=float(cfg["swaps"].get("climb_mps") or cfg["mission"]["climb_mps"]),  # (D64 a)
                    takeoff_overhead_s=cfg["swaps"].get("takeoff_overhead_s"), end_plan=end_plan_record(cfg))     # (T9-112)
        path = os.path.join(out, f"ok_{n_sp}_{int(gap)}_{seed}.json")
        with open(path, "w") as f:
            json.dump(data, f, indent=1, default=str)
        # independent rebuild (every flight from the recorded times, no search)
        # (T9-81: was _schedule_from(...).planner, which a loaded schedule never has: ver was always None)
        from mission.swap_plan import verify_saved
        try:
            ver = verify_saved(json.load(open(path)), cfg, params, man)
        except Exception as exc:
            ver = {"rebuild": {"pass": False, "error": str(exc)[:200]}}
        if ver is not None:
            row["verify"] = all(v.get("pass") for v in ver.values())
            row["verify_min_sep_m"] = ver.get("separation", {}).get("min_m")
            data["verify"] = ver
            with open(path, "w") as f:
                json.dump(data, f, indent=1, default=str)
        row["file"] = path
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--margin", type=float, default=None, help="swaps.sep_margin_m (R_SAFE + this)")
    ap.add_argument("--spares", type=int, nargs="+", default=[11])
    ap.add_argument("--gaps", type=float, nargs="+", default=[40])
    ap.add_argument("--seeds", nargs="+", default=["0-27"])
    ap.add_argument("--procs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    a = ap.parse_args()
    cfg = load_config()
    cfg["mission"] = dict(cfg["mission"], mode="inflight")
    apply_overrides(cfg, a.set)
    if a.margin is not None:
        cfg["swaps"] = dict(cfg["swaps"], sep_margin_m=a.margin)
    from mission.swaps import apply_inflight_layers
    apply_inflight_layers(cfg)                    # (T9-58: as run.py does for mission.mode inflight)
    params = load_params(cfg["params_file"])
    man = kit_manifest(24)
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "search_args.json"), "w") as f:
        json.dump({"argv": sys.argv, "swaps": cfg["swaps"], "geofence": cfg["geofence"]}, f, indent=1, default=str)
    jobs = [(cfg, params, man, n, g, s, a.out) for n in a.spares for g in a.gaps for s in _seeds(a.seeds)]
    tsv = open(os.path.join(a.out, "search.tsv"), "a")
    n_ok = 0
    t = time.time()
    with get_context("fork").Pool(a.procs) as pool:
        for row in pool.imap_unordered(_one, jobs):
            n_ok += bool(row.get("ok"))
            tsv.write("\t".join(str(row.get(k, "")) for k in ("spares", "gap", "seed", "ok", "jobs", "min_sep_m",
                                                               "pad_use", "verify", "verify_min_sep_m", "s", "why"))
                      + "\n")
            tsv.flush()
            print(f"[{time.time() - t:6.0f} s] {row['spares']} spares gap {row['gap']:.0f} v{row['seed']}: "
                  f"{'OK' if row.get('ok') else 'no'} jobs {row['jobs']} sep {row.get('min_sep_m')} "
                  f"verify {row.get('verify')} | {str(row['why'])[:140]}", flush=True)
    print(f"done: {n_ok} complete of {len(jobs)} in {time.time() - t:.0f} s")


if __name__ == "__main__":
    main()
