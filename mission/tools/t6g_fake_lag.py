#!/usr/bin/env python3
"""
t6g_fake_lag.py - calibrate the dry runs' fake drone against the real one (task T6g, item 7).

T6e gave the fake drone a command delay and a telemetry delay (0.2 s + 0.2 s) so that the
dry run would fail the way the T6d night did. But in normal flight it then lagged about
2.6 m behind our commanded point, while the real drone lags about 0.8 m (T6d logs: 0.77 m
at 8.5 m/s), so the leash fired 100-300 times per drone in the dry runs.

This tool flies ONE fake drone (mission/tools/t5_dry_run.py FakeDrone, the same code the
dry runs use) through the real speed governor on a hand-stepped clock, with no simulator:
  * a straight 400 m leg at cruise (the smoothed route of the flight library);
  * reports the lag at cruise: the distance between our commanded point and where the
    drone's telemetry says it is, the way it was measured on the real drone;
  * and the leash count on that leg (should be 0 in normal flight).
It does this for a grid of (command delay, telemetry delay) pairs and prints a table.

    python3 -m mission.tools.t6g_fake_lag [--cruise 8.5]

Pure Python; prints only. The chosen pair goes into mission.yaml's fake_drone block by hand.
"""

import argparse
import statistics

from mission.fleet import Motion, SpeedGovernor, leg_route, parse_manifest
from mission.settings import load_config
from mission.tools.t5_dry_run import FakeDrone
from mission.tools.t6a_dry_run import kit_manifest


class StepClock:
    """A clock we move by hand (the fake drone steps its physics up to it)."""
    speedup = 1e9

    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def cruise_lag(cfg, cmd_delay, tel_delay, cruise):
    """Fly a 400 m leg at `cruise`; return (median lag at cruise m, max lag m, leash count)."""
    dcfg = dict(cfg["fake_drone"], command_delay_s=cmd_delay, telemetry_delay_s=tel_delay)
    cfg = dict(cfg, speed_mps=cruise)
    info = parse_manifest(kit_manifest(1))[0]
    clock = StepClock()
    motion = Motion.from_config(cfg)
    d = FakeDrone(info, clock, motion, cfg["fleet"], dcfg)
    d.set_guided()
    d.arm()
    d.ap.p[2] = d.ap.target[2] = 70.0
    d.history = []
    gov = SpeedGovernor.from_config(d, clock, cfg)
    x0, y0 = d.ap.p[0], d.ap.p[1]
    route = leg_route((x0, y0), (x0 + 400.0, y0), motion)
    rate = cfg["fleet"]["route_rate_hz"]
    lags = []
    t = 0.0
    while t <= route.duration + 5.0:
        x, y, vx, vy, ax, ay, *_ = route.ref(min(t, route.duration))
        gov.send(x, y, 70.0, velocity=(vx, vy, 0.0), acceleration=(ax, ay, 0.0))
        tel = d.telemetry()
        if abs((vx * vx + vy * vy) ** 0.5 - cruise) < 0.05:   # at cruise (not ramping)
            lags.append(((gov.g[0] - tel.x) ** 2 + (gov.g[1] - tel.y) ** 2) ** 0.5)
        clock.t += 1.0 / rate
        t += 1.0 / rate
    return statistics.median(lags), max(lags), gov.stats["leash"]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--cruise", type=float, default=8.5)
    a = ap.parse_args()
    cfg = load_config()
    print(f"cruise {a.cruise} m/s; real drone (T6d logs): about 0.77 m behind at 8.5 m/s")
    print("cmd_delay_s tel_delay_s  lag_median_m  lag_max_m  leash_count")
    for cd in (0.0, 0.03, 0.05, 0.1, 0.2):
        for td in (0.0, 0.03, 0.05, 0.1, 0.2):
            med, mx, leash = cruise_lag(cfg, cd, td, a.cruise)
            print(f"{cd:11.2f} {td:11.2f}  {med:12.2f}  {mx:9.2f}  {leash:11d}")
