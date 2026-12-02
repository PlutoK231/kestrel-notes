#!/usr/bin/env python3
"""
t6a_dry_run.py - the full mission (mission/run.py) with FAKE drones, no simulator (task T6a).

Fake drones (mission/tools/t5_dry_run.py; since T6c they fly like the autopilot) on a clock running
`speedup` times faster than the wall clock. The pads are laid out exactly as the kit lays
them out (uavsim/uavsim/site.py: 4 x 6 grid, 6 m apart, nearest-the-forest row first), and
the drone count is whatever the planner asks for. Real agents, radio, logs and panel.

    python3 -m mission.tools.t6a_dry_run [--seed N] [--speedup S] [--recall-at SEC] [--profile P]
                                         [--alt-layers] [--monitor test|evaluation] [--old-landing]

--recall-at SEC presses Recall (through the panel's own function) SEC sim seconds after the
first launch grant: the recall-during-launch check.
Not evidence of flight behaviour: it checks the logic, timing and separation geometry.
"""

import argparse
import copy
import json
import os
import sys

from mission.mission_plan import fleet_size
from mission.run import apply_overrides, apply_profile, main
from mission.settings import REPO_ROOT, load_config, load_params
from mission.tools.t5_dry_run import FakeFleet


MANIFEST_500M = "mission/tests/fixtures/manifest_4drones.json"        # the 500 m world (kit before 23 Nov)
MANIFEST_1KM = "mission/tests/fixtures/manifest_4drones_1km.json"     # the 1 km world (kit of 23-24 Nov, D72)


def kit_manifest(n, base=None):
    """A manifest like the kit's for n drones (pads as uavsim/site.py places them). base: the
    4-drone manifest to grow (a path in the repo); default the config's world.default_manifest
    (T11: the 1 km world; MANIFEST_500M for the old one)."""
    if base is None:
        from mission.settings import load_config
        base = os.environ.get("UAVX_WORLD_MANIFEST") or load_config()["world"]["default_manifest"]
    m = json.load(open(os.path.join(REPO_ROOT, base)))
    v0 = m["vehicles"][0]
    from mission.pad_layout import manifest_for        # T12 Rev 2: the pads of the layout in use
    return manifest_for(n, m)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--speedup", type=float, default=3.0)
    ap.add_argument("--recall-at", type=float, default=None)
    ap.add_argument("--profile", default=None)
    ap.add_argument("--log-hz", type=float, default=5.0)
    ap.add_argument("--alt-layers", action="store_true", help="T6c 3c: alternate return layers on")
    ap.add_argument("--monitor", choices=["test", "evaluation"], default=None)
    # T6e: fake-drone model terms for experiments (default: the fake_drone block of mission.yaml)
    ap.add_argument("--cmd-delay", type=float, default=None, help="fake_drone.command_delay_s")
    ap.add_argument("--tel-delay", type=float, default=None, help="fake_drone.telemetry_delay_s")
    ap.add_argument("--chase-cap", type=float, default=None, help="fake_drone.autopilot_speed_mps")
    ap.add_argument("--accel-ff-gain", type=float, default=None, help="T6g: fake_drone.accel_ff_gain")
    ap.add_argument("--tag", default="", help="extra text in the run folder name")
    ap.add_argument("--no-leash", action="store_true", help="T6e: the governor WITHOUT its leash (the T6d code)")
    ap.add_argument("--port", type=int, default=None, help="panel port (default 8080 + seed)")
    ap.add_argument("--old-landing", action="store_true",
                    help="T6g: the T6e landing (everyone moves up at once at cruise, no point-0 gate, "
                         "leash copies the real speed, no hold reaction time), for comparison")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="T6h: override a mission.yaml value (dotted key, YAML value), e.g. "
                         "--set mission.recall_pad_sep_m=0")
    a = ap.parse_args()
    # --set first, then the profile (as mission.run does), so --set recall_lab.KEY reaches the
    # mission settings when --profile recall_lab merges them (T6j).
    cfg = load_config()
    apply_overrides(cfg, a.set)
    cfg = apply_profile(cfg, a.profile)
    fd = dict(cfg["fake_drone"])
    for key, val in (("command_delay_s", a.cmd_delay), ("telemetry_delay_s", a.tel_delay),
                     ("autopilot_speed_mps", a.chase_cap), ("accel_ff_gain", a.accel_ff_gain)):
        if val is not None:
            fd[key] = val
    cfg["fake_drone"] = fd
    if a.no_leash:
        cfg["governor"] = dict(cfg["governor"], leash_m=None, leash_mps=None)
    if a.old_landing:
        cfg["governor"] = dict(cfg["governor"], no_ratchet=False)
        cfg["mission"] = dict(cfg["mission"], calm_landing=False, hold_reaction_s=0.0, recall_mode="queue")
    # Telemetry at 5 Hz in the dry run (T6c): closest approaches and fake-drone speeds are
    # measured from it, so 1 Hz would miss the worst moment.
    # The run folder names the seed (parallel dry runs started in the same second).
    tag = f"{cfg['mission']['run_tag']}_dry_s{a.seed}" + ("_alt" if a.alt_layers else "") + a.tag
    cfg["mission"] = dict(cfg["mission"], seed=a.seed, log_hz=a.log_hz, run_tag=tag,
                          alternate_return_layers=a.alt_layers or cfg["mission"]["alternate_return_layers"])
    cfg["panel"] = dict(cfg["panel"], port=a.port or 8080 + a.seed)       # parallel dry runs
    params = load_params(cfg["params_file"])
    base = kit_manifest(24)
    n_s, n_r, _l, _g = fleet_size(cfg, params, base, cfg["mission"]["extent_override"])
    man = kit_manifest(n_s + n_r)
    sys.exit(main(cfg, man, FakeFleet(man, cfg, a.speedup), profile=None, recall_at=a.recall_at,
                  monitor=a.monitor))
