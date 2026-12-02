#!/usr/bin/env python3
"""
t12_fake_fit.py - T12 Rev 2 item 3 / Review 3 item 2: is the fake autopilot honest at 14-15 m/s?
It flies the SAME tracks as the real speed test (analysis/t12 caches: fit_<speed>.npz, kit true positions)
with the fake autopilot, through the same Follower and SpeedGovernor, in one deterministic loop, and
prints the same numbers for both side by side. No simulator. Used to choose mission.yaml fake_drone.

    python3 -m mission.tools.t12_fake_fit CACHE_DIR [KEY=VALUE ...]     fake_drone overrides
"""
import json
import math
import sys
import types

import numpy as np

from mission.agents.follower import Follower
from mission.fleet import SpeedGovernor
from mission.settings import load_config
from mission.tools.fake_autopilot import FakeAutopilot

DT = 0.5
K = 13


class StepClock:
    """A clock that moves only when told to (the fake drone reads it)."""
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class D:
    """What the governor needs of a drone: send_target and telemetry, on the fake physics."""
    def __init__(self, fake, clock, dcfg, name):
        self.ap, self.clock, self.name, self.dcfg = fake, clock, name, dcfg
        self.pend, self.hist = [], []

    def common_time(self):
        return self.clock()

    def telemetry(self):
        dl = float(self.dcfg.get("telemetry_delay_s", 0.0))
        p, v = list(self.ap.p), list(self.ap.v)
        for t, pp, vv in self.hist:
            if t <= self.clock() - dl:
                p, v = pp, vv
        return types.SimpleNamespace(x=p[0], y=p[1], z=p[2], vx=v[0], vy=v[1], vz=v[2], mode="GUIDED", armed=True,
                                     speed=math.hypot(v[0], v[1]))

    def send_target(self, x, y, z, heading_deg=None, velocity=None, acceleration=None):
        self.pend.append((self.clock() + float(self.dcfg.get("command_delay_s", 0.0)), ([x, y, z], velocity, acceleration)))

    def step(self, h):
        while self.pend and self.pend[0][0] <= self.clock():
            self.ap.set_target(*self.pend.pop(0)[1])
        self.ap.step(h)
        self.hist.append((self.clock(), list(self.ap.p), list(self.ap.v)))
        self.hist = self.hist[-40:]


def fly_fake(track, phases, speed, accel, cfg):
    """The fake drone's true positions [(t, x, y, z)] at 10 Hz flying one recorded track from its first
    'to-start' point (the drone already at 40 m, standing still)."""
    c = dict(cfg)
    c["mission"] = dict(cfg["mission"], speed_ceiling_mps=speed)
    c["speed_limit_mps"], c["accel_mps2"] = speed, accel
    clock = StepClock()
    i0 = next(i for i, x in enumerate(phases) if x == "to-start")
    ap = FakeAutopilot([track[i0, 1], track[i0, 2], track[i0, 3]], cfg["fake_drone"])
    d = D(ap, clock, cfg["fake_drone"], "fake")
    d.hist = [(-1.0, list(ap.p), [0, 0, 0])]
    clock.t = float(track[i0, 0])
    gov = SpeedGovernor.from_config(d, clock, c)
    cc = cfg.get("conductor") or {}
    gov.set_vertical_limits(speed_mps=float(cc.get("vertical_max_mps", 5.0)), accel_mps2=float(cc.get("vertical_accel_mps2", 2.5)))
    f = Follower("fake", on_ground=False)
    out, seq, next_send, next_ctl = [], 0, -1.0, clock.t
    end = float(track[[i for i, x in enumerate(phases) if x == "descent"][0], 0]) if "descent" in phases else float(track[-1, 0])
    h = float(cfg["fake_drone"]["physics_step_s"])
    while clock.t < end:
        rel = clock.t
        if rel >= next_send:
            i = max(0, min(len(track) - K, int(math.floor(rel / DT))))
            seq += 1
            f.on_track({"seq": seq, "t_start": float(track[i, 0]), "dt": DT, "points": track[i:i + K, 1:4].copy(), "arm": False, "land_k": None})
            next_send = math.floor(rel) + 1.0
        if rel >= next_ctl:
            pos, vel, acc, mode = f.step(rel)
            if pos is not None:
                gov.send(float(pos[0]), float(pos[1]), float(pos[2]), velocity=tuple(float(x) for x in vel),
                         acceleration=tuple(float(x) for x in acc[:2]))
            next_ctl += 0.1
            out.append((rel, *ap.p))
        clock.t += h
        d.step(h)
    return np.array(out)


def metrics(p, track, phases, speed, accel):
    """The comparison numbers of one flight from 10 Hz true positions p = [(t, x, y, z)]."""
    ts, xyz, ph = track[:, 0], track[:, 1:4], list(phases)
    r = {}
    for name in ("out", "back", "climb", "sink"):
        idx = [i for i, x in enumerate(ph) if x == name]
        a, b = ts[idx[0]], ts[idx[-1]]
        m = (p[:, 0] >= a) & (p[:, 0] <= b + 0.5)
        q = p[m]
        want = np.array([np.interp(q[:, 0], ts, xyz[:, c]) for c in range(3)]).T
        err = np.linalg.norm(q[:, 1:4] - want, axis=1)
        j = np.minimum(np.arange(len(q)) + 10, len(q) - 1)
        v1 = np.linalg.norm(q[j, 1:3] - q[:, 1:3], axis=1) / np.maximum(q[j, 0] - q[:, 0], 1e-6)
        v1 = v1[(q[j, 0] - q[:, 0]) > 0.9]
        if name in ("out", "back"):
            r[name + "_peak1s"], r[name + "_err50"], r[name + "_err99"] = float(v1.max()), float(np.percentile(err, 50)), float(np.percentile(err, 99))
        else:
            r[name + "_err99"], r[name + "_top"] = float(np.percentile(err, 99)), float(max(q[:, 3].max() - xyz[idx[0]:idx[-1] + 1, 2].max(), 0.0))
        if name == "out":
            k0 = int(np.searchsorted(p[:, 0], b - speed / accel))
            v = np.hypot(np.gradient(p[:, 1]), np.gradient(p[:, 2])) / np.maximum(np.gradient(p[:, 0]), 1e-6)
            k1 = next((k for k in range(k0, len(p)) if p[k, 0] > b and v[k] < 0.3), None)
            if k1:
                r["stop_m"] = float(np.linalg.norm(np.diff(p[k0:k1 + 1, 1:3], axis=0), axis=1).sum())
                r["stop_s"] = float(p[k1, 0] - p[k0, 0])
                u = (xyz[idx[-1], :2] - xyz[idx[-1] - 6, :2])
                u = u / max(1e-9, float(np.linalg.norm(u)))
                r["past_m"] = float(max(0.0, np.max((p[k0:k1 + 1, 1:3] - xyz[idx[-1], :2]) @ u)))
    return r


def mean(rs):
    ks = set().union(*[set(r) for r in rs])
    return {k: float(np.mean([r[k] for r in rs if k in r])) for k in ks}


def compare(cache_dir, cfg, speeds=(10, 12, 14, 15)):
    res = {}
    for v in speeds:
        z = np.load(f"{cache_dir}/fit_{v:g}.npz")
        names = [k[2:] for k in z.files if k.startswith("p_")]
        acc = float(z["accel"])
        real = mean([metrics(z["p_" + n], z["t_" + n], z["h_" + n], v, acc) for n in names])
        fk = mean([metrics(fly_fake(z["t_" + n], list(z["h_" + n]), v, acc, cfg), z["t_" + n], z["h_" + n], v, acc) for n in names[:1]])
        res[v] = (real, fk)
    return res


if __name__ == "__main__":
    cfg = load_config()
    for kv in sys.argv[2:]:
        k, v = kv.split("=")
        cfg["fake_drone"][k] = float(v)
    R = compare(sys.argv[1], cfg)
    keys = ["out_peak1s", "back_peak1s", "out_err50", "out_err99", "back_err99", "stop_m", "stop_s", "past_m", "climb_err99", "climb_top", "sink_err99", "sink_top"]
    for k in keys:
        print(f"{k:12s} " + "   ".join(f"{v:g}: real {R[v][0].get(k, float('nan')):6.2f} fake {R[v][1].get(k, float('nan')):6.2f}" for v in R))
