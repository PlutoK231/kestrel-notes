#!/usr/bin/env python3
"""
run_queue.py - the overnight queue runner (task T6d). Runs on the cloud NODE (the host,
not inside the container), started by tools/batch/start_queue.sh inside a tmux session so
it keeps going when every SSH connection and the developer's session have closed.

    python3 tools/batch/run_queue.py                 the real queue (tools/batch/queue.yaml)
    python3 tools/batch/run_queue.py --dry           self-test: 3 short dry runs with fake
                                                     drones (no simulator), a few minutes each
    python3 tools/batch/run_queue.py --batch NAME    use another batch name (resume / test)

For every run in the queue, in order:
  1. Health checks: the container is running and sees the GPU (nvidia-smi); at least 20 GB
     of free disk; no simulator or mission left over from before (tools/sim_down.sh must
     say "none"). After 'uavsim up', Gazebo's renderer must be NVIDIA, never llvmpipe
     (T6b's check). If the GPU check fails, the container is restarted once and checked
     again; if it still fails, the queue STOPS and says why.
  2. 'uavsim up' with the run's seed, --team mpstme_skyquest and GZ_IP=127.0.0.1; wait
     until every drone's autopilot is running.
  3. 'python3 -m mission.run' (harness monitor in 'test' mode, the mission.yaml default:
     a breach ends that run, the queue moves on) under a WATCHDOG: past the run's max_min
     wall minutes it is stopped and marked TIMEOUT.
  4. tools/sim_down.sh (must end with "none"; otherwise leftovers are killed and noted).
  5. Post-run checks, only after the run (fair play): analysis.speed_check,
     analysis.t6a_check, analysis.t6b_score.
  6. The small result files (CLAUDE.md rule 9) are copied to runs/batch_<batch>/<label>/
     in a separate git worktree (~/uavx-batch/<batch>, branch batch/<batch>), a row is
     added to SUMMARY.md, and the branch is committed and PUSHED at once, so every
     finished run survives a later crash.
Resume: runs/batch_<batch>/state.json lists the finished runs; starting again skips them.
The runner NEVER deletes or powers off the node (the owner does that).

T6j (recall lab) LANES: --lanes N runs the queue on N CPU-only simulations side by side, one
container per lane (tools/lab/lane_container.sh: uavx_lab_1 .. uavx_lab_N, each with its own
network, GZ_PARTITION, kit run folder and render log). The parent process splits the runs over
the lanes (a run's `lane:` field, else round-robin), starts one child runner per lane
(--container uavx_lab_K --cpu-only --lane K) and waits for all of them. Each lane's health
checks, clean-up and leftover checks touch ONLY its own container. All lanes write to the one
batch worktree; a file lock makes their commits and pushes take turns. Each lane keeps its own
state_laneK.json / SUMMARY_laneK.md; the parent writes the combined SUMMARY.md at the end.
--cpu-only: no GPU checks; after 'uavsim up' the runner instead records whether Gazebo drew
anything (the camera-free lab drone should leave no render log).
"""

import argparse
import datetime
import fcntl
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import time

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CONTAINER = "meity_uav_challenge"
WS = "/workspace"                          # the repo, as the container sees it
TEAM = "mpstme_skyquest"                   # D24
MIN_FREE_GB = 20
SPEED_LIMIT = 9.9                          # D18
HOME = os.path.expanduser("~/uavx-batch")  # git worktrees of batch branches + status file
STATUS = os.path.join(HOME, "status.json")  # what tools/batch/status.sh shows
CPU_ONLY = False                           # T6j lab lanes: no GPU, nothing rendered
LANE = None                                # T6j: this child's lane number (None = no lanes)
ROS = "source /opt/ros/humble/setup.bash"
MISSION_PATTERN = "[p]ython3 -m mission\\.(run|tools\\.t6a_dry_run)"   # [p]: pkill skips itself
KEEP_FILES = ["summary.json", "t6a_check.json", "t6b_score.json", "speed_check.json", "pois.csv",
              "plan.json", "check_speed.txt", "check_t6a.txt", "check_t6b.txt",
              "lab_check.json", "check_lab.txt",          # T6j: the lab's freeze / no-path check
              # T7r2: our checks, the same checks on the kit's true positions, the timeline
              "t7r2_check.json", "t7r2_kit_check.json", "check_t7r2.txt", "check_t7r2_kit.txt",
              "check_team_log.txt", "timeline_plan.txt",
              # T9 (Review 3): the in-flight swap checks and the COMMAND / PHYSICS breach tags
              "t9_check.json", "check_t9.txt", "breach_tags.json", "check_breach.txt", "swap_schedule.txt"]
KEEP_IMAGES = 4                            # a few report images (2 reports: crop + frame)

# The self-test queue (--dry): fake drones, small area, recall soon after START. The third
# run has a 1-minute watchdog on purpose, to prove that TIMEOUT works.
# T7r2 (22 Nov): the T6 small profile no longer plans (the T7r2 planner wants 4 relays and a
# spare), so the self-test flies full-size T7r2 dry runs at 3x (6x: the agents could not keep up,
# 19.87 m at fly-out, 22 Nov): the same mission program and
# the same T7r2 checks the lab queue uses (about 8-10 min each).
DRY_RUNS = [
    {"label": "dry_a", "dry": True, "t7r2": True, "seed": 41, "expected_min": 10, "max_min": 25},
    {"label": "dry_b", "dry": True, "t7r2": True, "seed": 42, "expected_min": 10, "max_min": 25},
    {"label": "dry_c_watchdog", "dry": True, "t7r2": True, "seed": 43, "expected_min": 10, "max_min": 1},
]


# ----- small helpers ----------------------------------------------------------------------
def stamp(t=None):
    """Local (node) time and UTC, e.g. '2026-11-10 01:30 IST (20:00 UTC)'."""
    t = t or time.time()
    loc = datetime.datetime.fromtimestamp(t).astimezone()
    utc = datetime.datetime.fromtimestamp(t, datetime.timezone.utc)
    return f"{loc:%Y-%m-%d %H:%M} {loc.tzname()} ({utc:%H:%M} UTC)"


class Log:
    """Prints with a time stamp and appends to the batch's queue.log (committed with results)."""

    def __init__(self):
        self.path = None

    def __call__(self, msg):
        line = f"{datetime.datetime.now():%Y-%m-%d %H:%M:%S} {msg}"
        print(line, flush=True)
        if self.path:
            with open(self.path, "a") as f:
                f.write(line + "\n")


log = Log()


def sh(cmd, timeout=None, cwd=None):
    """Run a host command. Returns (exit code, stdout+stderr). Never raises."""
    try:
        p = subprocess.run(cmd, shell=isinstance(cmd, str), capture_output=True, text=True,
                           timeout=timeout, cwd=cwd)
        return p.returncode, (p.stdout or "") + (p.stderr or "")
    except subprocess.TimeoutExpired as e:
        return 124, f"TIMEOUT after {timeout} s: {e}"
    except Exception as e:                                 # noqa: BLE001 (keep the queue alive)
        return 125, f"ERROR: {e}"


def dexec(script, timeout=None):
    """Run a bash script inside the container, from /workspace, ROS sourced, GZ_IP set."""
    return sh(["docker", "exec", "-e", "GZ_IP=127.0.0.1", CONTAINER, "bash", "-c",
               f"{ROS} && cd {WS} && {script}"], timeout=timeout)


def write_status(**fields):
    os.makedirs(HOME, exist_ok=True)
    fields["updated"] = time.time()
    with open(STATUS + ".tmp", "w") as f:
        json.dump(fields, f, indent=1)
    os.replace(STATUS + ".tmp", STATUS)


def node_boot_time():
    rc, out = sh("uptime -s")
    try:
        return datetime.datetime.strptime(out.strip(), "%Y-%m-%d %H:%M:%S").timestamp()
    except ValueError:
        return None


# ----- health checks -------------------------------------------------------------------
def container_running():
    rc, out = sh(["docker", "inspect", "-f", "{{.State.Running}}", CONTAINER], timeout=30)
    return rc == 0 and out.strip() == "true"


def gpu_visible():
    rc, out = sh(["docker", "exec", CONTAINER, "nvidia-smi", "-L"], timeout=60)
    return rc == 0 and "GPU" in out, out.strip()[:200]


def restart_container():
    log("restarting the container (docker restart), then waiting for its set-up script")
    sh(["docker", "restart", CONTAINER], timeout=300)
    for _ in range(60):                                    # postCreate rebuilds plugins (~1 min)
        time.sleep(5)
        rc, out = sh(["docker", "exec", CONTAINER, "bash", "-c",
                      "pgrep -f '[p]ostCreate.sh' >/dev/null && echo busy || echo ready"], timeout=30)
        if rc == 0 and "ready" in out:
            return True
    return False


def renderer_check(since):
    """Gazebo's render log, written by THIS 'uavsim up' (newer than `since`): the renderer
    must be NVIDIA and never llvmpipe (software)."""
    rc, out = sh(["docker", "exec", CONTAINER, "bash", "-c",
                  "f=~/.gz/rendering/ogre2.log; stat -c %Y $f; grep -E 'GL_(VENDOR|RENDERER)' $f | tail -2"],
                 timeout=30)
    lines = out.strip().splitlines()
    if rc != 0 or not lines or not lines[0].isdigit():
        return False, "no render log"
    if int(lines[0]) < since - 5:
        return False, "render log is old (Gazebo did not write a new one)"
    text = " | ".join(l.split(": ", 1)[-1] for l in lines[1:])
    ok = "NVIDIA" in text and "llvmpipe" not in text.lower()
    return ok, text


def leftovers():
    """Simulator or mission processes still running in the container ('' = none)."""
    rc, out = sh(["docker", "exec", CONTAINER, "bash", "-c",
                  "ps -eo pid,etime,cmd | grep -E '[p]arameter_bridge|[s]im_vehicle|[a]rducopter|[g]z sim|"
                  "[u]avsim\\.|[p]ython3 -m mission\\.' || true"], timeout=30)
    return out.strip()


def sim_down(scenario_ws):
    """tools/sim_down.sh, then make sure nothing is left. Returns a note ('' if clean)."""
    rc, out = sh(f"UAVX_CONTAINER={CONTAINER} bash {os.path.join(REPO, 'tools', 'sim_down.sh')} {scenario_ws}",
                 timeout=300)                      # T6j: only THIS lane's container
    tail = out.strip().splitlines()[-1:] or [""]
    left = leftovers()
    if tail[0].strip() == "none" and not left:
        return ""
    log(f"sim_down did not end with 'none'; killing leftovers:\n{left}")
    sh(["docker", "exec", CONTAINER, "bash", "-c",
        "pkill -INT -f '" + MISSION_PATTERN + "'; sleep 5; "
        "pkill -9 -f '[p]arameter_bridge'; pkill -9 -f '[s]im_vehicle'; pkill -9 -f '[a]rducopter'; "
        "pkill -9 -f '[g]z sim'; pkill -9 -f '[u]avsim\\.'; pkill -9 -f '" + MISSION_PATTERN + "'; sleep 3"],
       timeout=120)
    left2 = leftovers()
    return "leftovers killed" + ("" if not left2 else f"; STILL RUNNING: {left2[:200]}")


def health(scenario_ws, dry):
    """Checks before a run. Returns (ok, notes). Restarts the container once if the GPU
    is not visible."""
    notes = []
    if CPU_ONLY and LANE is not None and not container_running():
        log(f"lab container {CONTAINER} not running: (re)creating it")
        rc, out = sh(["bash", os.path.join(REPO, "tools", "lab", "lane_container.sh"), str(LANE)], timeout=600)
        if rc != 0 or not container_running():
            return False, f"lab container {CONTAINER} does not start: {out.strip()[-200:]}"
        notes.append(f"lab container {CONTAINER} (re)created")
    elif not container_running():
        log("container not running: starting it")
        sh(["docker", "start", CONTAINER], timeout=120)
        restart_wait = restart_container()                 # wait for its set-up script
        if not container_running():
            return False, "container does not start"
        notes.append("container was stopped; started" + ("" if restart_wait else " (set-up not confirmed)"))
    ok, txt = (True, "cpu-only") if CPU_ONLY else gpu_visible()
    if not ok:
        notes.append(f"GPU not visible ({txt}); container restarted")
        restart_container()
        ok, txt = gpu_visible()
        if not ok:
            return False, f"GPU not visible in the container after a restart: {txt}"
    free_gb = shutil.disk_usage(REPO).free / 1e9
    if free_gb < MIN_FREE_GB:
        return False, f"only {free_gb:.1f} GB free disk (need {MIN_FREE_GB})"
    n = sim_down(scenario_ws)
    if n:
        notes.append("before the run: " + n)
        if "STILL RUNNING" in n:
            return False, "simulator processes cannot be stopped: " + n
    return True, "; ".join(notes)


# ----- one run ------------------------------------------------------------------------
def scenario_drones(scenario):
    with open(os.path.join(REPO, scenario)) as f:
        sc = yaml.safe_load(f)
    return sum(int(e.get("count", 1)) for e in sc.get("fleet", []))


def uavsim_up(run):
    """'uavsim up'; returns (ok, kit folder relative to the repo, note)."""
    sc_ws = f"{WS}/{run['scenario']}"
    t_up = time.time()
    rc, out = dexec(f"cd uavsim && ./bin/uavsim up {sc_ws} --seed {int(run['seed'])} --team {TEAM}", timeout=900)
    # T6j: a lab lane's team name carries the lane, so two lanes starting in the same second
    # never share a kit run folder (uavsim_runs/<team>_<time>).
    m = re.search(r"run log\s+(\S+)", out)
    kit = os.path.relpath(m.group(1), WS) if m else None
    if rc != 0 or not kit:
        return False, kit, f"uavsim up failed (exit {rc}): {out.strip()[-400:]}"
    n = scenario_drones(run["scenario"])
    for _ in range(120):                                   # wait for every autopilot
        rc2, c = sh(["docker", "exec", CONTAINER, "pgrep", "-c", "arducopter"], timeout=30)
        if c.strip().isdigit() and int(c.strip()) >= n:
            break
        time.sleep(5)
    else:
        return False, kit, f"only {c.strip()} of {n} autopilots started"
    time.sleep(10)
    if CPU_ONLY:
        ok, txt = renderer_check(t_up)
        drew = "nothing drawn (no new render log)" if txt.startswith(("no render log", "render log is old")) \
            else f"Gazebo DREW something: {txt}"
        return True, kit, f"cpu-only: {drew}"
    ok, txt = renderer_check(t_up)
    if not ok:
        return False, kit, f"RENDERER: {txt}"
    return True, kit, f"renderer: {txt}"


def run_mission(run, batch, log_rel):
    """Start the mission (or the dry run) inside the container and watch it. Returns
    (exit code or None, timed_out, our run folder relative to the repo, wall s)."""
    if run.get("dry") and run.get("profile") == "recall_lab":
        # T6j: the lab loop's own dry test - the same lab settings, fake drones, no simulator
        sets = " ".join("--set " + shlex.quote(f"{k}={json.dumps(v)}") for k, v in (run.get("overrides") or {}).items())
        cmd = (f"python3 -m mission.tools.t6a_dry_run --profile recall_lab --seed {int(run['seed'])} "
               f"--speedup 3 --port {8400 + int(LANE or 0)} {sets}")
    elif run.get("dry") and run.get("t7r2"):
        cmd = f"python3 -m mission.tools.t7r2_dry_run --seed {int(run['seed'])} --speedup 3 --no-panel"
    elif run.get("dry"):
        cmd = (f"python3 -m mission.tools.t6a_dry_run --profile t6a_small --seed {int(run['seed'])} "
               f"--speedup 3 --recall-at 60")
    elif run.get("t9"):
        # T9 (Review 3): the in-flight swap mission (mission.mode inflight + its schedule file in
        # the run's overrides); camera-off lab runs and camera missions. The harness monitor
        # stops a run only if two drones come within safety.stop_within_m (5 m, D57 c).
        sets = " ".join("--set " + shlex.quote(f"{k}={json.dumps(v) if not isinstance(v, str) else v}")
                        for k, v in (run.get("overrides") or {}).items())
        nocam = "--no-cameras" if run.get("no_cameras") else ""
        cmd = f"python3 -m mission.run {nocam} {sets}".strip()
    elif run.get("t7r2"):
        # T7r2: the two-sortie mission. Lab runs (camera-free lab drone) end at 1800 s + one
        # cycle; camera missions end on all 10 marker reports.
        sets = " ".join("--set " + shlex.quote(f"{k}={json.dumps(v)}") for k, v in (run.get("overrides") or {}).items())
        nocam = "--no-cameras" if run.get("no_cameras") else ""
        cmd = f"python3 -m mission.run {nocam} {sets}".strip()
    else:
        sets = " ".join("--set " + shlex.quote(f"{k}={json.dumps(v)}") for k, v in (run.get("overrides") or {}).items())
        prof = f"--profile {run['profile']}" if run.get("profile") else ""
        nocam = "--no-cameras" if run.get("profile") == "recall_lab" else ""   # T6j: no camera, no detection
        cmd = f"python3 -m mission.run {prof} {nocam} {sets}".strip()
    log(f"mission: {cmd}")
    # The mission writes this log from INSIDE the container, as the container's user (not
    # root). So the log folder must belong to that user: give it the owner of runs/ (found
    # by the T6d self-test: a root-owned folder made every run CRASH with 'Permission denied').
    log_dir = os.path.join(REPO, os.path.dirname(log_rel))
    os.makedirs(log_dir, exist_ok=True)
    owner = os.stat(os.path.join(REPO, "runs"))
    try:
        os.chown(log_dir, owner.st_uid, owner.st_gid)
    except OSError as e:
        log(f"could not hand {log_dir} to the container user: {e}")
    t0 = time.time()
    p = subprocess.Popen(["docker", "exec", "-e", "GZ_IP=127.0.0.1", CONTAINER, "bash", "-c",
                          f"{ROS} && cd {WS} && exec {cmd} > {log_rel} 2>&1"])
    deadline = t0 + float(run["max_min"]) * 60
    timed_out = False
    while p.poll() is None:
        if time.time() > deadline:
            timed_out = True
            log(f"WATCHDOG: past {run['max_min']} min, stopping the mission")
            sh(["docker", "exec", CONTAINER, "bash", "-c", f"pkill -INT -f '{MISSION_PATTERN}'"], timeout=30)
            try:
                p.wait(timeout=90)
            except subprocess.TimeoutExpired:
                sh(["docker", "exec", CONTAINER, "bash", "-c", f"pkill -9 -f '{MISSION_PATTERN}'"], timeout=30)
                p.kill()
            break
        write_status(batch=batch, label=run["label"], phase="mission", run_started=t0,
                     max_min=run["max_min"], expected_min=run["expected_min"])
        time.sleep(15)
    wall = time.time() - t0
    run_dir = None
    try:
        with open(os.path.join(REPO, log_rel)) as f:
            for line in f:
                m = re.search(r"run folder: (\S+)", line)
                if m:
                    run_dir = os.path.relpath(m.group(1), WS) if m.group(1).startswith(WS) else m.group(1)
    except OSError:
        pass
    return (None if timed_out else p.returncode), timed_out, run_dir, wall


def post_checks(run_dir, kit, dry, lab=False, t7r2=False, t9=False):
    """The three analysis scripts, after the run only. Their printed output is saved as
    check_*.txt in our run folder; each writes its own .json there too."""
    if t7r2 or t9:                                 # T7r2: our checks + the same on the kit log
        jobs = [("speed", f"python3 -m analysis.speed_check {kit if kit else '-'} {run_dir}"),
                ("t7r2", f"python3 -m analysis.t7r2_check {run_dir}"),
                ("team_log", f"python3 -m analysis.team_log_check {run_dir}")]
        if t9:                                     # T9: its own checks + the breach tags (D57 c)
            jobs += [("t9", f"python3 -m analysis.t9_check {run_dir}"),
                     ("breach", f"python3 -m analysis.breach_tag {run_dir}")]
        if kit:
            jobs.append(("t7r2_kit", f"python3 -m analysis.t7r2_kit_check {run_dir} {kit}"))
        if kit and not lab:                        # camera mission: reports vs the kit's ground truth
            jobs.append(("t6b", f"python3 -m analysis.t6b_score {run_dir} {kit}"))
        for name, cmd in jobs:
            rc, out = dexec(cmd, timeout=3600)
            with open(os.path.join(REPO, run_dir, f"check_{name}.txt"), "w") as f:
                f.write(f"$ {cmd}\n(exit {rc})\n{out}")
            log(f"check {name}: exit {rc}")
        return
    jobs = [("speed", f"python3 -m analysis.speed_check {kit if kit else '-'} {run_dir}"),
            ("t6a", f"python3 -m analysis.t6a_check {run_dir} {kit or ''}".strip())]
    if not dry and kit and not lab:
        jobs.append(("t6b", f"python3 -m analysis.t6b_score {run_dir} {kit}"))
    if lab:                                        # T6j: freezes, longest no-path gap
        jobs.append(("lab", f"python3 -m analysis.lab_check {run_dir} {kit or ''}".strip()))
    for name, cmd in jobs:
        rc, out = dexec(cmd, timeout=1800)
        with open(os.path.join(REPO, run_dir, f"check_{name}.txt"), "w") as f:
            f.write(f"$ {cmd}\n(exit {rc})\n{out}")
        log(f"check {name}: exit {rc}")


def load_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def judge_t7r2(row, run_dir, rc, timed_out, kit, cameras=False):
    """T7r2: PASS only if our check AND the kit-log check pass (every T7r2 check); camera
    missions also need all 10 markers reported, each within 10 s, and no false report."""
    d = os.path.join(REPO, run_dir) if run_dir else None
    s = load_json(os.path.join(d, "summary.json")) if d else None
    c = load_json(os.path.join(d, "t7r2_check.json")) if d else None
    k = load_json(os.path.join(d, "t7r2_kit_check.json")) if d else None
    fails = []
    if c:
        ch = c.get("checks", {})
        row["min_sep_ours_m"] = (ch.get("separation") or {}).get("airborne_min_m")
        row["max_cmd_mps"] = (ch.get("speed_cmd") or {}).get("max_commanded_mps")
        row["longest_sortie_s"] = (ch.get("battery") or {}).get("longest_sortie_s")
        row["lowest_battery"] = (ch.get("battery") or {}).get("lowest_battery_pct")
        fails += [f"ours:{n}" for n, v in ch.items() if not v.get("pass")]
    if k:
        kk = k.get("kit_10hz", {})
        row["min_sep_kit_m"] = (kk.get("separation_10hz") or {}).get("airborne_min_m")
        row["kit_peak_mps"] = (kk.get("speed_kit") or {}).get("peak_h_0p1s_mps")
        hops = (k.get("checks_on_kit_positions") or {}).get("hops") or {}
        row["kit_hops_m"] = [hops.get("max_hop_no_failure_m"), hops.get("max_hop_with_failure_m")]
        fails += [f"kit:{n}" for n in k.get("failed", [])]
    b = load_json(os.path.join(d, "t6b_score.json")) if (d and cameras) else None
    if b:
        row["markers"] = f"{b.get('reported_total')}/{b.get('of')}/{len(b.get('false_reports', []))}"
        lat = [r.get("latency_from_confirm_s") for r in b.get("reports", []) if r.get("latency_from_confirm_s") is not None]
        row["worst_report_s"] = max(lat) if lat else None
        if b.get("reported_total") != b.get("of"):
            fails.append("markers")
        if b.get("false_reports"):
            fails.append("false reports")
        if not b.get("all_within_10s_of_confirmation", True):
            fails.append("report > 10 s")
    if s:
        row["rtf"] = s.get("real_time_factor")
        row["mission_wall_min"] = round(s.get("wall_s", 0) / 60, 1)
        row["end"] = s.get("end")
    if timed_out:
        row["result"] = "TIMEOUT"
    elif not s:
        row["result"] = f"CRASH (exit {rc}, no summary.json)"
    elif not c or (kit and not k) or (cameras and kit and not b):
        row["result"] = "CRASH (post-run checks incomplete)" + (f"; FAIL: {', '.join(fails)}" if fails else "")
    elif fails:
        row["result"] = "FAIL: " + ", ".join(dict.fromkeys(fails))
    else:
        row["result"] = "PASS"


def judge_t9(row, run_dir, rc, timed_out, kit, cameras=False):
    """T9: PASS only if analysis.t9_check passes (separation >= R_SAFE, coverage, hops, pads,
    pad use, battery, handovers, clean end) AND, with a kit log, the kit's own 10 Hz positions
    keep R_SAFE; camera missions also need the markers as in T7r2."""
    judge_t7r2(row, run_dir, rc, timed_out, kit, cameras=cameras)   # fills the common columns
    d = os.path.join(REPO, run_dir) if run_dir else None
    c = load_json(os.path.join(d, "t9_check.json")) if d else None
    s = load_json(os.path.join(d, "summary.json")) if d else None
    bt = load_json(os.path.join(d, "breach_tags.json")) if d else None
    fails = []
    if c:
        fails += [f"ours:{list(f)[0]}" for f in c.get("failures", [])]
        row["handovers"] = (c.get("checks", {}).get("handovers") or {}).get("count")
    if bt:
        row["breaches"] = f"COMMAND {bt.get('command')} / PHYSICS {bt.get('physics')}"
    if row.get("min_sep_kit_m") is not None and s and row["min_sep_kit_m"] < (s.get("params") or {}).get("R_SAFE", 20.0):
        fails.append("kit:separation")
    if row.get("markers") and cameras:
        r, of, nf = row["markers"].split("/")
        if r != of:
            fails.append("markers")
        if nf != "0":
            fails.append("false reports")
    if timed_out:
        row["result"] = "TIMEOUT"
    elif not s:
        row["result"] = f"CRASH (exit {rc}, no summary.json)"
    elif not c:
        row["result"] = "CRASH (t9_check missing)"
    elif fails:
        row["result"] = "FAIL: " + ", ".join(dict.fromkeys(fails))
    else:
        row["result"] = "PASS"


def judge(row, run_dir, rc, timed_out, dry, lab=False, disturbed=False):
    """Fill the SUMMARY row from the run's files and decide PASS / FAIL / TIMEOUT / CRASH."""
    d = os.path.join(REPO, run_dir) if run_dir else None
    s = load_json(os.path.join(d, "summary.json")) if d else None
    a = load_json(os.path.join(d, "t6a_check.json")) if d else None
    b = load_json(os.path.join(d, "t6b_score.json")) if d else None
    sp = load_json(os.path.join(d, "speed_check.json")) if d else None
    fails = []
    if a:
        c = a.get("closest_m", {})
        # A zone where no two drones flew together has metres = null: skip it (T6d self-test).
        pairs = [v["metres"] for k, v in c.items()
                 if k.startswith("airborne_pair") and v and v.get("metres") is not None]
        row["closest_pair_m"] = min(pairs) if pairs else None
        row["closest_parked_m"] = (c.get("airborne_to_parked") or {}).get("metres")
        row["geofence"] = a.get("geofence_breaches")
        conn = [v["share"] for v in (a.get("connectivity_takeoff_to_landing") or {}).values()]
        row["connectivity"] = min(conn) if conn else None
        row["landing_s"] = a.get("landing_duration_s_after_recall")
        if a.get("airborne_pairs_below_R_SAFE", 0) > 0:
            fails.append("separation")
        if a.get("parked_pairs_below_parked_min", 0) > 0:
            fails.append("apron 5.5 m")
        if a.get("geofence_breaches", 0) > 0:
            fails.append("geofence")
        if not a.get("all_landed_on_own_pad"):
            fails.append("own pad")
        if not a.get("all_sorties_within_cap"):
            fails.append("sortie cap")
        if not a.get("connectivity_all_100pct") and not (lab and disturbed):
            fails.append("connectivity")
    if sp:
        key = "kit_pose_log" if "kit_pose_log" in sp else "our_telemetry"
        win = "over_0.1s" if key == "kit_pose_log" else "over_0.2s"
        best = max(((max(v[win]["horizontal"]["max_mps"], v[win]["3d"]["max_mps"]), n)
                    for n, v in sp[key].items()), default=(None, None))
        row["max_speed"], row["max_speed_drone"] = best
        row["speed_source"] = "kit log" if key == "kit_pose_log" else "telemetry (dry)"
        if best[0] is not None and best[0] > SPEED_LIMIT:
            fails.append("speed")
    lc = load_json(os.path.join(d, "lab_check.json")) if (d and lab) else None
    if lab and lc:
        # T6j section 4: on a disturbance run no drone may be without a path for more than
        # 10 s (100 % otherwise, checked above); a freeze is a fail.
        row["longest_no_path_s"] = lc.get("longest_no_path_s")
        row["freezes"] = lc.get("freezes")
        row["give_ways"] = lc.get("give_ways")
        row["disturbance"] = lc.get("disturbance")
        if disturbed and (lc.get("longest_no_path_s") or 0) > 10.0:
            fails.append("no path > 10 s")
        if lc.get("freezes"):
            fails.append("freeze")
    if b:
        ds = b.get("during_sweep", {})
        row["markers"] = f"{ds.get('reported')}/{ds.get('appeared')}/{len(b.get('false_reports', []))}"
        row["markers_total"] = f"{b.get('reported_total')}/{b.get('of')}"
        lat = [r.get("latency_from_confirm_s") for r in b.get("reports", []) if r.get("latency_from_confirm_s") is not None]
        row["worst_report_s"] = max(lat) if lat else None
        if b.get("false_reports"):
            fails.append("false reports")
        if not b.get("all_within_10s_of_confirmation", True):
            fails.append("report > 10 s")
        if not b.get("all_with_both_images", True):
            fails.append("report images")
    if s:
        row["rtf"] = s.get("real_time_factor")
        row["mission_wall_min"] = round(s.get("wall_s", 0) / 60, 1)
        row["end"] = s.get("end")
        lags = [abs(l) for v in (s.get("turn_lags_m") or {}).values() for _k, l in v[1:]]
        row["max_turn_lag_m"] = max(lags) if lags else None
        if not s.get("ok"):
            fails.append(f"harness stop ({str(s.get('end'))[:80]})")
    if timed_out:
        row["result"] = "TIMEOUT"
    elif not s:
        row["result"] = f"CRASH (exit {rc}, no summary.json)"
    elif not a or not sp or (not dry and not lab and not b) or (lab and not lc):
        row["result"] = "CRASH (post-run checks incomplete)" + (f"; FAIL: {', '.join(fails)}" if fails else "")
    elif fails:
        row["result"] = "FAIL: " + ", ".join(dict.fromkeys(fails))
    else:
        row["result"] = "PASS"


def save_results(wt_dir, label, run_dir, mission_log, row):
    """Copy the small files (CLAUDE.md rule 9) into the batch worktree."""
    out = os.path.join(wt_dir, label)
    os.makedirs(out, exist_ok=True)
    if run_dir:
        src = os.path.join(REPO, run_dir)
        for name in KEEP_FILES:
            if os.path.exists(os.path.join(src, name)):
                shutil.copy2(os.path.join(src, name), out)
        imgs = sorted(f for f in os.listdir(os.path.join(src, "images"))
                      if f.startswith("report_")) if os.path.isdir(os.path.join(src, "images")) else []
        if imgs:
            os.makedirs(os.path.join(out, "images"), exist_ok=True)
            for f in imgs[:KEEP_IMAGES]:
                shutil.copy2(os.path.join(src, "images", f), os.path.join(out, "images"))
    ml = os.path.join(REPO, mission_log)
    if os.path.exists(ml):
        with open(ml, "rb") as f:
            data = f.read()
        with open(os.path.join(out, "stdout.log"), "wb") as f:
            f.write(data if len(data) < 300_000 else b"[... first part cut ...]\n" + data[-300_000:])
    with open(os.path.join(out, "run_info.json"), "w") as f:
        json.dump(row, f, indent=1, default=str)


# ----- git (a separate worktree, so the developer's checkout is never touched) ---------
def git(args, cwd, timeout=120):
    return sh(["git"] + args, cwd=cwd, timeout=timeout)


def ensure_worktree(batch):
    branch, path = f"batch/{batch}", os.path.join(HOME, batch)
    if os.path.isdir(os.path.join(path, ".git")) or os.path.isfile(os.path.join(path, ".git")):
        return path, branch
    os.makedirs(HOME, exist_ok=True)
    git(["worktree", "prune"], REPO)
    git(["fetch", "origin", branch], REPO, timeout=300)
    if git(["rev-parse", "--verify", "--quiet", branch], REPO)[0] == 0:
        rc, out = git(["worktree", "add", path, branch], REPO)
    elif git(["rev-parse", "--verify", "--quiet", f"origin/{branch}"], REPO)[0] == 0:
        rc, out = git(["worktree", "add", "-b", branch, path, f"origin/{branch}"], REPO)
    else:
        rc, out = git(["worktree", "add", "-b", branch, path, "HEAD"], REPO)
    if rc != 0:
        raise SystemExit(f"cannot create the git worktree for {branch}: {out}")
    return path, branch


def commit_push(wt, branch, message):
    """Commit everything in the batch folder and push. A failed push is retried 3 times and
    then logged; the commit stays local and goes with the next push. T6j: lanes share the
    worktree, so a file lock makes them take turns."""
    with open(os.path.join(HOME, f".lock_{branch.replace('/', '_')}"), "w") as lk:
        fcntl.flock(lk, fcntl.LOCK_EX)
        try:
            return _commit_push(wt, branch, message)
        finally:
            fcntl.flock(lk, fcntl.LOCK_UN)


def _commit_push(wt, branch, message):
    git(["add", "-A", "."], wt)
    rc, out = git(["commit", "-q", "-m", message + "\n\nCo-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"], wt)
    if rc != 0 and "nothing to commit" not in out:
        log(f"git commit problem: {out.strip()[:300]}")
    for attempt in range(3):
        rc, out = git(["push", "-q", "-u", "origin", branch], wt, timeout=300)
        if rc == 0:
            log(f"pushed to {branch}")
            return True
        log(f"push failed (attempt {attempt + 1}): {out.strip()[:300]}")
        time.sleep(30)
    return False


# ----- SUMMARY.md --------------------------------------------------------------------
def fmt(v, nd=2, suffix=""):
    if v is None or v == "":
        return "-"
    if isinstance(v, float):
        return f"{v:.{nd}f}{suffix}"
    return f"{v}{suffix}"


def write_summary(path, state, runs, done):
    s = state
    lines = [f"# Overnight batch `{s['batch']}`",
             "",
             "Written by `tools/batch/run_queue.py` (task T6d) after every run. Plain-English guide to the "
             "columns at the bottom.",
             "",
             f"- **Queue started:** {stamp(s['first_start'])}" +
             (f" (restarted {len(s['starts']) - 1} time(s), last {stamp(s['starts'][-1])})" if len(s["starts"]) > 1 else ""),
             f"- **Queue ended:** {stamp(s['end']) if s.get('end') else 'still running'}",
             f"- **Code:** branch `{s.get('code_branch')}`, commit `{s.get('code_commit')}`",
             f"- **Node time:** node up since {stamp(s['boot']) if s.get('boot') else '?'}; "
             f"{((s.get('end') or time.time()) - s['boot']) / 3600:.1f} h so far" if s.get("boot") else "- **Node time:** ?",
             f"- **Runs:** {len(s['rows'])} of {len(runs)} finished",
             "",
             "| Run | Seed | Result | Closest airborne pair (m) | Closest landing-to-parked (m) | Max speed m/s (drone) | "
             "Geofence exits | Markers: reported / appeared during sweep / false | Worst confirm-to-GCS (s) | "
             "Connectivity (lowest drone) | Largest turn lag (m) | Real-time factor | Wall time (min) |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    if any(r.get("t7r2") for r in runs):
        # T7r2 table: our checks and the same checks on the kit's true positions
        lines[-2:] = ["| Run | Seed | Result | Closest airborne pair m (ours / kit 10 Hz) | Max commanded m/s | "
                      "Kit-log peak m/s | Hops m kit (no failure / failure) | Longest sortie s | Lowest battery % | "
                      "Real-time factor | Wall time (min) |",
                      "|---|---|---|---|---|---|---|---|---|---|---|"]
        for r in s["rows"]:
            lines.append(f"| {r['label']} | {r['seed']} | **{r['result']}** | {fmt(r.get('min_sep_ours_m'))} / "
                         f"{fmt(r.get('min_sep_kit_m'))} | {fmt(r.get('max_cmd_mps'))} | {fmt(r.get('kit_peak_mps'))} | "
                         f"{' / '.join(fmt(h) for h in (r.get('kit_hops_m') or [None, None]))} | "
                         f"{fmt(r.get('longest_sortie_s'), 0)} | {fmt(r.get('lowest_battery'), 0)} | "
                         f"{fmt(r.get('rtf'), 3)} | {fmt(r.get('wall_min'), 0)} |"
                         + (f" markers reported/of/false {r['markers']}, worst report {fmt(r.get('worst_report_s'))} s"
                            if r.get("markers") else ""))
        notes = [r for r in s["rows"] if r.get("notes")]
        if notes:
            lines += ["", "**Notes per run**", ""] + [f"- {r['label']}: {r['notes']}" for r in notes]
        lines += ["", "**Result** PASS = every T7r2 check passes in `t7r2_check.json` (our logs) AND in "
                  "`t7r2_kit_check.json` (the same checks on the kit's 10 Hz true positions, plus a 10 Hz "
                  "separation pass and landings within 1 m of the pad)."]
        with open(path, "w") as f:
            f.write("\n".join(lines) + "\n")
        return
    for r in s["rows"]:
        spd = "-" if r.get("max_speed") is None else \
            f"{r['max_speed']:.2f} ({str(r.get('max_speed_drone', '')).replace('ardupilot_iris_gimbal_', '#')}" \
            f"{', ' + r['speed_source'] if r.get('speed_source') != 'kit log' else ''})"
        conn = "-" if r.get("connectivity") is None else f"{100 * r['connectivity']:.1f}%"
        lines.append(f"| {r['label']} | {r['seed']} | **{r['result']}** | {fmt(r.get('closest_pair_m'))} | "
                     f"{fmt(r.get('closest_parked_m'))} | {spd} | {fmt(r.get('geofence'))} | {fmt(r.get('markers'))} | "
                     f"{fmt(r.get('worst_report_s'))} | {conn} | {fmt(r.get('max_turn_lag_m'))} | {fmt(r.get('rtf'), 3)} | "
                     f"{fmt(r.get('wall_min'), 0)} |")
    notes = [r for r in s["rows"] if r.get("notes")]
    if notes:
        lines += ["", "**Notes per run**", ""]
        lines += [f"- {r['label']}: {r['notes']}" for r in notes]
    lines += ["",
              "**Columns:** *Result* PASS = every hard limit met (pairs >= R_SAFE, landing-to-parked >= 5.5 m, "
              "no geofence exit, kit-log speed <= 9.9 m/s, own pads, sorties within the cap, 100% connectivity, "
              "no false reports, reports within 10 s with both images). FAIL names the limit. TIMEOUT = stopped by "
              "the watchdog. CRASH = the run or its checks did not finish. SKIPPED = not run. "
              "*Max speed* comes from the organisers' 10 Hz pose log (0.1 s differences). *Markers* counts only "
              "markers that appeared while the line was sweeping. *Turn lag* = how far a surveyor was behind the "
              "shared schedule at a turn (D29), largest over all turns after the first. *Wall time* = the whole run "
              "including start-up and checks. Full numbers: each run's folder (`summary.json`, `t6a_check.json`, "
              "`t6b_score.json`, `speed_check.json`, `run_info.json`).",
              ""]
    if done:
        lines += [f"**QUEUE DONE** {stamp(s.get('end'))}" + (f" (stopped early: {s['stopped']})" if s.get("stopped") else "")]
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


# ----- the queue ---------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="UAV-X overnight queue runner (T6d)")
    ap.add_argument("--dry", action="store_true", help="self-test with fake drones (no simulator)")
    ap.add_argument("--queue", default=os.path.join(REPO, "tools", "batch", "queue.yaml"))
    ap.add_argument("--batch", help="batch name (default: from queue.yaml; --dry: selftest-<time>)")
    # T6j recall lab
    ap.add_argument("--lanes", type=int, default=None, help="run the queue on N CPU-only lab lanes at once")
    ap.add_argument("--container", default=None, help="(lane child) the container to use")
    ap.add_argument("--cpu-only", action="store_true", help="no GPU checks (camera-free lab drone)")
    ap.add_argument("--lane", type=int, default=None, help="(lane child) this lane's number")
    a = ap.parse_args()
    global CONTAINER, CPU_ONLY, LANE, TEAM, STATUS
    if a.container:
        CONTAINER = a.container
    CPU_ONLY, LANE = a.cpu_only, a.lane
    if LANE is not None:
        TEAM = f"{TEAM}_lab{LANE}"                     # own kit run folders per lane
        STATUS = os.path.join(HOME, f"status_lane{LANE}.json")

    if a.dry:
        runs = [dict(r, scenario="mission/scenarios/t6a_small.yaml") for r in DRY_RUNS]
        batch = a.batch or f"selftest-{datetime.datetime.now():%Y%m%d-%H%M}"
    else:
        with open(a.queue) as f:
            q = yaml.safe_load(f)
        runs, batch = q["runs"], a.batch or str(q["batch"])
    labels = [r["label"] for r in runs]
    if len(set(labels)) != len(labels):
        raise SystemExit("queue.yaml: labels must be unique")
    if a.lanes:
        return run_lanes(a, runs, batch)

    wt, branch = ensure_worktree(batch)
    out_dir = os.path.join(wt, "runs", f"batch_{batch}")
    os.makedirs(out_dir, exist_ok=True)
    sfx = f"_lane{LANE}" if LANE is not None else ""      # T6j: one set of files per lane
    log.path = os.path.join(out_dir, f"queue{sfx}.log")
    state_path = os.path.join(out_dir, f"state{sfx}.json")
    state = load_json(state_path) or {"batch": batch, "first_start": time.time(), "starts": [], "rows": []}
    state["starts"].append(time.time())
    state["end"], state["stopped"] = None, None
    state["boot"] = node_boot_time()
    state["code_branch"] = sh(["git", "rev-parse", "--abbrev-ref", "HEAD"], cwd=REPO)[1].strip()
    state["code_commit"] = sh(["git", "rev-parse", "--short", "HEAD"], cwd=REPO)[1].strip()
    finished = {r["label"] for r in state["rows"]}
    log(f"queue '{batch}' starting: {len(runs)} runs, {len(finished)} already finished; results -> {branch}")

    def save(msg, done=False):
        with open(state_path, "w") as f:
            json.dump(state, f, indent=1, default=str)
        write_summary(os.path.join(out_dir, f"SUMMARY{sfx}.md"), state, runs, done)
        commit_push(wt, branch, msg)

    save(f"batch {batch}: queue started")
    for i, run in enumerate(runs):
        if run["label"] in finished:
            log(f"[{run['label']}] already finished: skipped (resume)")
            continue
        sc_ws = f"{WS}/{run['scenario']}"
        row = {"label": run["label"], "seed": run["seed"], "started": stamp(), "notes": ""}
        t_start = time.time()
        write_status(batch=batch, label=run["label"], phase="health checks", run_started=t_start,
                     max_min=run["max_min"], expected_min=run["expected_min"])
        log(f"[{run['label']}] run {i + 1} of {len(runs)}: health checks")
        ok, note = health(sc_ws, run.get("dry"))
        row["notes"] = note
        if not ok:
            log(f"QUEUE STOPPED: {note}")
            state["stopped"] = note
            for r in runs[i:]:
                if r["label"] not in finished:
                    state["rows"].append({"label": r["label"], "seed": r["seed"], "result": "SKIPPED",
                                          "notes": f"queue stopped: {note}"})
            break
        kit = None
        if not run.get("dry"):
            write_status(batch=batch, label=run["label"], phase="uavsim up", run_started=t_start,
                         max_min=run["max_min"], expected_min=run["expected_min"])
            log(f"[{run['label']}] uavsim up, seed {run['seed']}")
            ok, kit, note = uavsim_up(run)
            log(f"[{run['label']}] {note}")
            if not ok and note.startswith("RENDERER"):
                # T6b's check failed: restart the container once and try again
                sim_down(sc_ws)
                restart_container()
                ok, kit, note = uavsim_up(run)
                row["notes"] += f"; renderer check failed once, container restarted ({note})"
                if not ok and note.startswith("RENDERER"):
                    sim_down(sc_ws)
                    log(f"QUEUE STOPPED: {note}")
                    state["stopped"] = f"GPU renderer: {note}"
                    for r in runs[i:]:
                        if r["label"] not in finished:
                            state["rows"].append({"label": r["label"], "seed": r["seed"], "result": "SKIPPED",
                                                  "notes": f"queue stopped: {note}"})
                    break
            if not ok:
                row["notes"] += f"; {note}"
                row["result"] = "CRASH (uavsim up)"
                row["kit_dir"] = kit
                sim_down(sc_ws)
                row["wall_min"] = (time.time() - t_start) / 60
                state["rows"].append(row)
                save_results(out_dir, run["label"], None, "-", row)
                save(f"batch {batch}: {run['label']} {row['result']}")
                continue
        row["kit_dir"] = kit
        mission_log = f"runs/batch_logs/{batch}_{run['label']}.log"   # labels are unique across lanes
        rc, timed_out, run_dir, wall = run_mission(run, batch, mission_log)
        row["run_dir"], row["mission_exit"] = run_dir, rc
        log(f"[{run['label']}] mission ended: exit {rc}, timeout {timed_out}, {wall / 60:.1f} min, folder {run_dir}")
        write_status(batch=batch, label=run["label"], phase="sim down + checks", run_started=t_start,
                     max_min=run["max_min"], expected_min=run["expected_min"])
        if not run.get("dry"):
            n = sim_down(sc_ws)
            if n:
                row["notes"] = (row["notes"] + "; after the run: " + n).strip("; ")
        else:
            n = sim_down(sc_ws)                            # nothing should be running; check anyway
            if n:
                row["notes"] = (row["notes"] + "; " + n).strip("; ")
        # From here on, a bug in OUR checking code must never end the night: it marks this
        # run CRASH (runner error) and the queue goes on (T6d self-test: a judging error
        # stopped the whole runner).
        try:
            if run_dir and os.path.isdir(os.path.join(REPO, run_dir)) and os.path.exists(os.path.join(REPO, run_dir, "summary.json")):
                post_checks(run_dir, kit, run.get("dry"),
                            lab=run.get("profile") == "recall_lab" or bool(run.get("no_cameras")),
                            t7r2=bool(run.get("t7r2")), t9=bool(run.get("t9")))
            if run.get("t9"):
                judge_t9(row, run_dir, rc, timed_out, kit, cameras=not run.get("no_cameras"))
            elif run.get("t7r2"):
                judge_t7r2(row, run_dir, rc, timed_out, kit, cameras=not run.get("no_cameras"))
            else:
                judge(row, run_dir, rc, timed_out, run.get("dry"), lab=run.get("profile") == "recall_lab",
                      disturbed=bool(run.get("disturbance")))
        except Exception as e:                             # noqa: BLE001 (keep the queue alive)
            log(f"[{run['label']}] runner error while checking: {e!r}")
            row["result"] = f"CRASH (runner error while checking: {type(e).__name__})"
            row["notes"] = (row["notes"] + f"; runner error: {e!r}"[:300]).strip("; ")
        row["wall_min"] = (time.time() - t_start) / 60
        row["ended"] = stamp()
        if run.get("label") == "dry_c_watchdog":
            row["notes"] = (row["notes"] + "; watchdog test: 1-minute limit on purpose, TIMEOUT expected").strip("; ")
        log(f"[{run['label']}] RESULT {row['result']}")
        state["rows"].append(row)
        try:
            save_results(out_dir, run["label"], run_dir, mission_log, row)
        except Exception as e:                             # noqa: BLE001
            log(f"[{run['label']}] could not copy all result files: {e!r}")
            row["notes"] = (row["notes"] + f"; result files incomplete: {e!r}"[:300]).strip("; ")
        save(f"batch {batch}: {run['label']} {row['result']}")
    state["end"] = time.time()
    write_status(batch=batch, label=None, phase="QUEUE DONE", run_started=None)
    log("QUEUE DONE" + (f" (stopped early: {state['stopped']})" if state.get("stopped") else ""))
    save(f"batch {batch}: QUEUE DONE", done=True)


def run_lanes(a, runs, batch):
    """T6j: the parent of N lab lanes. Splits the runs (a run's `lane:` field, else
    round-robin), makes sure each lane's container is up, starts one child runner per lane
    and waits. Then writes the combined SUMMARY.md (every lane's rows) and pushes it."""
    n = a.lanes
    wt, branch = ensure_worktree(batch)               # once, before the children race for it
    out_dir = os.path.join(wt, "runs", f"batch_{batch}")
    os.makedirs(out_dir, exist_ok=True)
    log.path = os.path.join(out_dir, "queue.log")
    per = {k: [] for k in range(1, n + 1)}
    for i, r in enumerate(runs):
        per[int(r.get("lane") or (i % n) + 1)].append(r)
    qdir = os.path.join(HOME, "lanes")
    os.makedirs(qdir, exist_ok=True)
    children = []
    log(f"lab batch '{batch}': {len(runs)} runs on {n} lanes -> {branch}")
    for k, rs in per.items():
        if not rs:
            continue
        rc, out = sh(["bash", os.path.join(REPO, "tools", "lab", "lane_container.sh"), str(k)], timeout=600)
        log(f"lane {k}: {out.strip()[-120:]} ({len(rs)} run(s): {', '.join(r['label'] for r in rs)})")
        qf = os.path.join(qdir, f"{batch}_lane{k}.yaml")
        with open(qf, "w") as f:
            yaml.safe_dump({"batch": batch, "runs": rs}, f)
        lf = open(os.path.join(HOME, f"runner_{batch}_lane{k}.log"), "w")
        children.append((k, subprocess.Popen([sys.executable, os.path.abspath(__file__), "--queue", qf,
                                              "--batch", batch, "--container", f"uavx_lab_{k}",
                                              "--cpu-only", "--lane", str(k)], stdout=lf, stderr=subprocess.STDOUT)))
        time.sleep(3)                                 # stagger the 'uavsim up' starts a little
    for k, p in children:
        p.wait()
        log(f"lane {k} finished (exit {p.returncode})")
    rows = []
    for k in per:
        st = load_json(os.path.join(out_dir, f"state_lane{k}.json"))
        rows += [dict(r, lane=k) for r in (st or {}).get("rows", [])]
    state = {"batch": batch, "first_start": time.time(), "starts": [time.time()], "rows": rows,
             "end": time.time(), "boot": node_boot_time(),
             "code_branch": sh(["git", "rev-parse", "--abbrev-ref", "HEAD"], cwd=REPO)[1].strip(),
             "code_commit": sh(["git", "rev-parse", "--short", "HEAD"], cwd=REPO)[1].strip()}
    write_summary(os.path.join(out_dir, "SUMMARY.md"), state, runs, True)
    commit_push(wt, branch, f"batch {batch}: all {n} lanes done")
    log("LANES DONE")


if __name__ == "__main__":
    main()
