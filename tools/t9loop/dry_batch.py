#!/usr/bin/env python3
"""
dry_batch.py - T9 (D56 pass ladder, rung 1): many full-size dry runs at once.

A batch is a YAML file listing dry runs (fake autopilot, no simulator):

    name: b001                      # the batch folder: runs/t9_batches/<name>/
    procs: 8                        # dry runs at once (one per core you can spare)
    speedup: 2.0                    # the fake clock (T6h: <= 2 keeps the tables fresh)
    set: [swaps.schedule_file=runs/swap_plans/rev2_m6/ok_11_40_3.json]    # for every run
    runs:
      - {label: s1, seed: 1}
      - {label: kill_relay_mid, seed: 2, kill: ["relay:1@middle:3"]}
      - {label: loss10, seed: 3, radio: ["0:loss:0.1"], set: [...]}

For each run: python -m mission.tools.t9_dry_run ... then python -m analysis.t9_check on its
run folder. Results: runs/t9_batches/<name>/<label>/{stdout.log, t9_check.json, run_dir.txt}
and one row per run in runs/t9_batches/<name>/SUMMARY.md as soon as it ends. When every run
has ended the file runs/t9_batches/<name>/DONE is written (the watcher waits for it).
Runs already finished (t9_check.json present) are skipped, so a stopped batch can simply be
started again (the backstop does that).

    python3 tools/t9loop/dry_batch.py tools/t9loop/batches/b001.yaml
"""

import glob
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, REPO)                          # for analysis.dry_health (T9-82)
PY = os.environ.get("UAVX_PY", os.path.expanduser("~/.venvs/uavx/bin/python"))


BIG_TABLES = ("tables.csv", "links.csv")       # ~75 % of a full dry run's ~1 GB; text, gzip makes them ~10x smaller


def compress_run(run_dir):
    """After a run's checks: gzip its two biggest tables (LOSSLESS; `gunzip` gives the file back;
    every reader goes through mission.logs.open_table, which reads both forms). Why: on 29 Nov
    18:05 IST 469 run folders of ~1 GB had filled the 243 GB disk and b018 and r005 died with
    "No space left on device". Never raises: a result must not be lost to housekeeping."""
    for name in BIG_TABLES:
        p = os.path.join(run_dir, name)
        try:
            if os.path.exists(p) and not os.path.exists(p + ".gz"):
                subprocess.run(["gzip", p], check=False, capture_output=True)
        except OSError:
            pass


def disk_free_gb(path=REPO):
    s = os.statvfs(path)
    return s.f_bavail * s.f_frsize / 1e9


def run_one(batch, r, out_dir):
    label = r["label"]
    d = os.path.join(out_dir, label)
    os.makedirs(d, exist_ok=True)
    if os.path.exists(os.path.join(d, "t9_check.json")):
        return label, "skipped (already done)"
    tag = f"_{batch['name']}_{label}"
    cmd = [PY, "-m", "mission.tools.t9_dry_run", "--seed", str(r.get("seed", 1)),
           "--speedup", str(r.get("speedup", batch.get("speedup", 2.0))), "--no-panel", "--tag", tag]
    for s in list(batch.get("set") or []) + list(r.get("set") or []):
        cmd += ["--set", s]
    if r.get("max_sim_s"):                        # (Review 6 replay library, quick mode)
        cmd += ["--max-sim-s", str(r["max_sim_s"])]
    for k in r.get("kill") or []:
        cmd += ["--kill", k]
    for k in r.get("radio") or []:
        cmd += ["--radio", k]
    t = time.time()
    with open(os.path.join(d, "stdout.log"), "w") as f:
        f.write(" ".join(cmd) + "\n")
        f.flush()
        try:
            rc = subprocess.run(cmd, cwd=REPO, stdout=f, stderr=subprocess.STDOUT,
                                timeout=float(batch.get("max_min", 150)) * 60.0).returncode
        except subprocess.TimeoutExpired:
            rc = "timeout"
    runs = sorted(glob.glob(os.path.join(REPO, "runs", f"*_T9_dry_s{r.get('seed', 1)}{tag}_*")))
    run_dir = runs[-1] if runs else None
    res = {"label": label, "rc": rc, "wall_min": round((time.time() - t) / 60.0, 1), "run_dir": run_dir}
    if run_dir:
        with open(os.path.join(d, "run_dir.txt"), "w") as f:
            f.write(run_dir + "\n")
        chk = subprocess.run([PY, "-m", "analysis.t9_check", run_dir], cwd=REPO, capture_output=True, text=True)
        try:
            c = json.load(open(os.path.join(run_dir, "t9_check.json")))
        except (OSError, ValueError):
            c = {"pass": False, "failures": [{"checker": chk.stderr[-500:]}], "checks": {}}
        summ = {}
        try:
            summ = json.load(open(os.path.join(run_dir, "summary.json")))
        except (OSError, ValueError):
            pass
        res.update(passed=bool(c.get("pass")), failures=[list(f)[0] for f in c.get("failures", [])],
                   sep=(c.get("checks", {}).get("separation") or {}).get("airborne_min_m",
                                                                           (c.get("checks", {}).get("separation") or {}).get("min_m")),
                   handovers=(c.get("checks", {}).get("handovers") or {}).get("count"),
                   exposure=c.get("checks", {}).get("exposure"),
                   breach_command=(c.get("checks", {}).get("breach_tags") or {}).get("command"),
                   breach_physics=(c.get("checks", {}).get("breach_tags") or {}).get("physics"),
                   end=str(summ.get("end_reason") or summ.get("end") or summ.get("stop_reason"))[:80],
                   sim_s=summ.get("sim_s") or summ.get("duration_s"))
        # T9-82: was the machine fast enough for this run to count? (analysis/dry_health.py)
        try:
            from analysis.dry_health import health
            res["health"] = health(run_dir)
        except Exception as exc:                  # never lose a result to the health check
            res["health"] = {"valid": True, "why": [f"health check failed: {exc}"]}
        compress_run(run_dir)                     # (after every check that reads the tables)
        c["batch_result"] = res
        with open(os.path.join(d, "t9_check.json"), "w") as f:
            json.dump(c, f, indent=1, default=str)
    else:
        res.update(passed=False, failures=["no run folder"])
        with open(os.path.join(d, "t9_check.json"), "w") as f:
            json.dump({"pass": False, "batch_result": res}, f, indent=1, default=str)
    verdict = "PASS" if res.get("passed") else "FAIL"
    h = res.get("health") or {}
    if not h.get("valid", True):                  # T9-82: machine too busy - neither pass nor fail
        verdict = "INVALID (" + "; ".join(h.get("why") or []) + f"; would be {verdict})"
    line = (f"| {label} | {r.get('seed', 1)} | {verdict} | "
            f"{', '.join(res.get('failures') or []) or '-'} | {res.get('sep')} | "
            f"{res.get('breach_command')}/{res.get('breach_physics')} | {res.get('handovers')} | "
            f"{res.get('end')} | {res.get('wall_min')} | {os.path.basename(run_dir or '-')} |\n")
    with open(os.path.join(out_dir, "SUMMARY.md"), "a") as f:
        f.write(line)
    return label, res


def main(path):
    batch = yaml.safe_load(open(path))
    out_dir = os.path.join(REPO, "runs", "t9_batches", batch["name"])
    os.makedirs(out_dir, exist_ok=True)
    if os.path.exists(os.path.join(out_dir, "DONE")):
        print(f"batch {batch['name']} is already DONE")
        return
    # A full dry run writes ~1 GB before it is compressed: refuse to start a batch the disk cannot
    # hold (29 Nov: a full disk killed b018 and r005 mid-run and nothing could be written at all).
    # Room needed: the runs in flight at full size (1.5 GB each), every run still to do at its compressed
    # size (~0.3 GB), and 5 GB to spare.
    left = sum(1 for r in batch["runs"] if not os.path.exists(os.path.join(out_dir, r["label"], "t9_check.json")))
    need_gb = 1.5 * min(int(batch.get("procs", 8)), left) + 0.3 * left + 5.0
    flag = os.path.join(out_dir, "DISK_FULL")
    if os.path.exists(flag):
        os.remove(flag)
    if disk_free_gb() < need_gb:
        msg = f"batch {batch['name']} NOT started: {disk_free_gb():.0f} GB free, needs {need_gb:.0f} GB"
        print(msg, flush=True)
        with open(flag, "w") as f:
            f.write(msg + "\n")
        sys.exit(2)
    with open(os.path.join(out_dir, "batch.yaml"), "w") as f:
        yaml.safe_dump(batch, f, sort_keys=False)
    with open(os.path.join(out_dir, "RUNNING"), "w") as f:
        f.write(f"{os.getpid()} {time.strftime('%F %T %Z')}\n")
    if not os.path.exists(os.path.join(out_dir, "SUMMARY.md")):
        with open(os.path.join(out_dir, "SUMMARY.md"), "w") as f:
            f.write(f"# Dry-run batch {batch['name']}\n\n{batch.get('note', '')}\n\n"
                    "| label | seed | result | failed checks | closest pair (m) | breaches COMMAND/PHYSICS | handovers | end | wall min | run |\n"
                    "|---|---|---|---|---|---|---|---|---|---|\n")
    with ThreadPoolExecutor(int(batch.get("procs", 8))) as ex:
        for label, res in ex.map(lambda r: run_one(batch, r, out_dir), batch["runs"]):
            print(label, res if isinstance(res, str) else {k: res.get(k) for k in ("passed", "failures", "sep", "end")},
                  flush=True)
    try:                                   # D57 c: the batch's breach table (COMMAND / PHYSICS)
        sys.path.insert(0, REPO)
        from analysis.breach_tag import batch_table
        with open(os.path.join(out_dir, "BREACHES.md"), "w") as f:
            f.write(f"# Breach tags (D57 c): {batch['name']}\n\n{batch_table(out_dir)}")
    except Exception as exc:               # never let the table stop the batch's DONE
        print(f"breach table failed: {exc}", flush=True)
    os.remove(os.path.join(out_dir, "RUNNING"))
    with open(os.path.join(out_dir, "DONE"), "w") as f:
        f.write(time.strftime("%F %T %Z") + "\n")
    print(f"batch {batch['name']} DONE")


if __name__ == "__main__":
    main(sys.argv[1])
