#!/usr/bin/env python3
"""
t6p_long_pass.py - long-pass speed check (task T6p). A TEST tool, not mission code.

ONE drone flies the mission's own sweep (mission/sweep.py LineSchedule, the same schedule
the line flies in mission/run.py) at the full-size surveyor slot x = the westmost lane and
the full-size turn points (both from the planner, using the manifest's search area), at a
cruise given on the command line (mission.yaml is not changed). No radio, no relays.

    uavsim up mission/scenarios/t6p_one.yaml --seed 6 --team mpstme_skyquest
    python3 -m mission.tools.t6p_long_pass --cruise 8.8 [--passes 6]

Take-off to 45 m, out to (x, 0), down to 20 m, then the schedule: the half pass 0 -> +y_turn
and `passes` full passes, then at rest at a turn point: climb to 70 m, fly home, descend to
10 m, LAND. Telemetry (10 Hz, sim time) and the pass start times go to
runs/mpstme_skyquest_T6p_<cruise>_<UTC time>/. Then: tools/sim_down.sh and
analysis/t6p_passes.py.
"""

import argparse
import csv
import json
import os
import sys
import threading
import time
from datetime import datetime, timezone

from mission.fleet import Fleet, load_manifest
from mission.mission_plan import fleet_size
from mission.settings import load_config, load_params, repo_path
from mission.sweep import LineSchedule

HEADING = 0.0


def schedule(cfg, params, manifest, cruise, passes):
    """The line schedule for the westmost slot at full size, at this cruise."""
    _ns, _nr, lanes, _gcs = fleet_size(cfg, params, manifest)
    return LineSchedule(lanes.xs[0], lanes.y_turn, passes, cruise, cfg["accel_mps2"],
                        cfg["fleet"]["route_smoothing_s"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cruise", type=float, required=True)
    ap.add_argument("--passes", type=int, default=6)
    a = ap.parse_args()
    cfg = load_config()
    params = load_params(cfg["params_file"])
    manifest = load_manifest(cfg["manifest"])
    sched = schedule(cfg, params, manifest, a.cruise, a.passes)
    name = manifest["vehicles"][0]["name"]
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_dir = os.path.join(repo_path("runs"), f"{cfg['team_name']}_T6p_{a.cruise:.1f}_{stamp}")
    os.makedirs(run_dir)
    json.dump(manifest, open(os.path.join(run_dir, "manifest.json"), "w"), indent=1)

    fleet = Fleet(manifest, cfg)
    r = fleet.connect_all()
    print(r.reason, flush=True)
    if not r:
        return 1
    fleet.sync_clocks()
    d = fleet.drone(name)
    state = {"seg": None}
    stop = threading.Event()

    def logger():
        with open(os.path.join(run_dir, "telemetry.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_common_s", "x", "y", "z", "vx", "vy", "vz", "speed_3d", "speed_h", "seg"])
            nxt = None
            while not stop.is_set():
                now = d.common_time()
                if now is not None and (nxt is None or now >= nxt):
                    t = d.telemetry()
                    w.writerow([f"{now:.3f}", f"{t.x:.3f}", f"{t.y:.3f}", f"{t.z:.3f}", f"{t.vx:.3f}",
                                f"{t.vy:.3f}", f"{t.vz:.3f}", f"{t.speed:.3f}",
                                f"{(t.vx ** 2 + t.vy ** 2) ** 0.5:.3f}", state["seg"] if state["seg"] is not None else ""])
                    nxt = now + 0.1 if nxt is None or now - nxt > 0.1 else nxt + 0.1
                time.sleep(0.01)

    th = threading.Thread(target=logger, daemon=True)
    th.start()

    def step(res):
        if not res:
            raise RuntimeError(res.reason)

    step(d.set_guided())
    step(d.arm())
    step(d.takeoff(cfg["transit_out_alt_m"]))
    step(d.fly_to(sched.x, 0.0, cfg["transit_out_alt_m"], HEADING))
    step(d.change_altitude(cfg["survey_alt_m"], HEADING))
    # The sweep: same schedule as the line in the mission.
    t0 = d.common_time() + 1.0
    rate = cfg["fleet"]["route_rate_hz"]
    print(f"sweep start at {t0:.2f}, cruise {a.cruise}, duration {sched.duration:.1f} s", flush=True)
    nxt = t0
    while True:
        now = d.common_time()
        tau = now - t0
        if tau >= sched.duration:
            x, y, *_ = sched.ref(sched.duration)
            d.send_target(x, y, cfg["survey_alt_m"], HEADING, velocity=(0.0, 0.0, 0.0))
            if d.telemetry().speed <= cfg["fleet"]["arrive_speed_mps"]:
                break
        elif tau >= 0 and now >= nxt:
            x, y, vx, vy, ax, ay, seg, _c = sched.ref(tau)
            state["seg"] = seg
            step(d.send_target(x, y, cfg["survey_alt_m"], HEADING, velocity=(vx, vy, 0.0),
                               acceleration=(ax, ay, 0.0)))
            nxt += 1.0 / rate
            if nxt < now:
                nxt = now + 1.0 / rate
        time.sleep(0.01)
    state["seg"] = None
    json.dump({"t0": t0, "cruise": a.cruise, "x": sched.x, "y_turn": sched.y_turn, "starts": sched.starts,
               "duration": sched.duration, "drone": name},
              open(os.path.join(run_dir, "schedule.json"), "w"), indent=1)
    px, py = manifest["vehicles"][0]["spawn"]["enu"][:2]
    step(d.change_altitude(cfg["transit_back_alt_m"], HEADING))
    step(d.fly_to(px, py, cfg["transit_back_alt_m"], HEADING, tolerance_m=cfg["fleet"]["land_align_tolerance_m"]))
    step(d.change_altitude(cfg["agents"]["land_from_m"], HEADING))
    step(d.set_mode("LAND"))
    step(d.wait_disarmed())
    time.sleep(2)
    stop.set()
    th.join()
    fleet.close()
    print(f"done; run folder: {run_dir}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
