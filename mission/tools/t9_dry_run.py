#!/usr/bin/env python3
"""
t9_dry_run.py - the T9 in-flight swap mission (mission/run.py, mission.mode inflight) with FAKE drones.

The fake drones fly like the autopilot (mission/tools/fake_autopilot.py), on a clock running
`speedup` times faster than the wall clock; the pads are the kit's (4 x 6 grid); the drone
count is --drones (default 24: every pad of the kit). Real agents, radio, logs, panel and the
T7r2 checks + the T9 checks. No cameras: the mission ends at 1800 s + one cycle. The swap
schedule is searched once (minutes) and cached in runs/swap_plans/

    python3 -m mission.tools.t9_dry_run [--seed N] [--speedup S] [--kill SPEC ...]
                                          [--radio T:NAME:VALUE ...] [--set KEY=VALUE ...] [--tag T]

--kill relay:1@middle:2   kill relay 1 when the line is at y = 0 in pass 2 of sortie 1
--kill relay:2@turn:3:s2  ... at the turn that starts pass 3, in sortie 2
--kill surveyor:4@120     ... 120 s after START of sortie 1
--radio 0:ber:1e-4        radio change T s after the first take-off (panel parameters)
Not evidence of flight behaviour: it checks the logic, timing and geometry.
"""

import argparse
import sys

from mission.run import apply_overrides, main
from mission.settings import load_config, load_params
from mission.tools.t5_dry_run import FakeFleet
from mission.tools.t6a_dry_run import kit_manifest


def parse_kill(spec):
    """'relay:1@middle:2[:s2]' -> {target, at, pass, sortie}; 'surveyor:4@120' -> at = 120 s."""
    target, _, when = spec.partition("@")
    parts = when.split(":") if when else ["middle", "2"]
    out = {"target": target, "sortie": 1}
    if parts[-1].startswith("s"):
        out["sortie"] = int(parts.pop()[1:])
    try:
        out["at"] = float(parts[0])
    except ValueError:
        out["at"] = parts[0]
        out["pass"] = int(parts[1]) if len(parts) > 1 else 2
    return out


if __name__ == "__main__":
    # Diagnostics: 'kill -USR1 <pid>' writes every thread's stack to the run's log (a run that
    # seems stuck can be inspected without stopping it).
    import faulthandler
    import signal
    faulthandler.register(signal.SIGUSR1, all_threads=True)
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--speedup", type=float, default=3.0)
    ap.add_argument("--log-hz", type=float, default=5.0)
    ap.add_argument("--kill", action="append", default=[])
    ap.add_argument("--radio", action="append", default=[], help="T:NAME:VALUE")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    ap.add_argument("--tag", default="")
    ap.add_argument("--drones", type=int, default=24)
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--no-panel", action="store_true")
    ap.add_argument("--max-sim-s", type=float, default=4000.0,
                    help="end the run after this many sim s (Review 6 replay library, quick mode)")
    ap.add_argument("--clock-cap", type=float, default=0.25,
                    help="largest wall-time step of the fake clock (s); 0 = off (see FakeClock)")
    a = ap.parse_args()
    cfg = load_config()
    apply_overrides(cfg, a.set)
    m = dict(cfg["mission"])
    m["kills"] = list(m.get("kills") or []) + [parse_kill(k) for k in a.kill]
    m["radio_schedule"] = [[float(t), n, float(v)] for t, n, v in (r.split(":") for r in a.radio)]
    m.update(seed=a.seed, log_hz=a.log_hz, run_tag=f"T9_dry_s{a.seed}{a.tag}", mode="inflight", max_sim_s=a.max_sim_s,
             tables_hz=1.0)
    cfg["mission"] = m
    # D57 c: a dry run never stops for separation, however close (every breach is logged)
    sf = dict(cfg.get("safety") or {})
    cfg["safety"] = dict(sf, stop_within_m=float(sf.get("dry_stop_within_m", 0.0)))
    cfg["panel"] = dict(cfg["panel"], port=a.port or 8100 + a.seed, enabled=not a.no_panel)
    # Heartbeat fragments are most of the radio's CPU on this laptop: not written to
    # packets.csv.gz in dry runs (their counts stay in summary.json).
    cfg["radio"] = dict(cfg["radio"], log_heartbeat_packets=False)
    params = load_params(cfg["params_file"])
    man = kit_manifest(a.drones)
    fleet = FakeFleet(man, cfg, a.speedup, max_step_wall_s=a.clock_cap or None)
    rc = main(cfg, man, fleet, profile=None, cameras=False)
    # Report the machine pauses the fake clock absorbed (see FakeClock).
    import glob
    import json
    import os
    from mission.settings import repo_path
    runs = sorted(glob.glob(os.path.join(repo_path(cfg["mission"]["runs_dir"]), f"*_{cfg['mission']['run_tag']}_*")))
    if runs:
        path = os.path.join(runs[-1], "summary.json")
        summ = json.load(open(path))
        summ["fake_clock"] = {"max_step_wall_s": a.clock_cap, "stalls_absorbed": fleet.clock.stalls,
                              "stalled_wall_s": round(fleet.clock.stalled_wall_s, 2), "speedup": a.speedup}
        json.dump(summ, open(path, "w"), indent=1, default=str)
        print(f"fake clock: {fleet.clock.stalls} machine pauses absorbed ({fleet.clock.stalled_wall_s:.1f} wall s)")
    sys.exit(rc)
