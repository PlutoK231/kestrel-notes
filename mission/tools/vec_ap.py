"""VecAutopilot: mission/tools/fake_autopilot.py's FakeAutopilot for N drones at once (numpy).
Same equations, same order; tested against the scalar class (test_vec_ap below)."""
import math
import numpy as np


def _clamp_rows(x, y, cap):
    n = np.hypot(x, y)
    s = np.where(n > cap, cap / np.maximum(n, 1e-12), 1.0)
    s = np.where(cap > 0, s, 1.0)
    return x * s, y * s


def _sqrt_ctrl(e, p, accel):
    lin = accel / (p * p)
    return np.where(e <= lin, p * e, np.sqrt(np.maximum(0.0, 2.0 * accel * (e - lin / 2.0))))


class VecAutopilot:
    def __init__(self, P, cfg):
        self.c = cfg
        self.p = np.array(P, float)
        N = len(self.p)
        self.v = np.zeros((N, 3))
        self.a = np.zeros((N, 2))
        self.target = self.p.copy()
        self.vff = np.zeros((N, 3))
        self.aff = np.zeros((N, 2))
        self.has_vff = np.zeros(N, bool)
        self.land_rate = np.full(N, np.nan)
        self.active = np.ones(N, bool)          # drones not active are frozen (on the ground)

    def set_target(self, idx, xyz, vel, acc):
        self.target[idx] = xyz
        self.vff[idx] = vel
        self.aff[idx] = acc[:, :2] if acc.ndim == 2 else acc
        self.has_vff[idx] = True
        self.land_rate[idx] = np.nan

    def land(self, i, rate):
        self.target[i] = self.p[i]
        self.vff[i] = 0.0
        self.aff[i] = 0.0
        self.land_rate[i] = rate

    def step(self, dt):
        c = self.c
        A = self.active
        landing = ~np.isnan(self.land_rate)
        fly = A & ~landing
        # target moves on with the feed-forward
        self.target[fly, :2] += self.vff[fly, :2] * dt + 0.5 * self.aff[fly] * dt * dt
        self.vff[fly, :2] += self.aff[fly] * dt
        self.target[fly, 2] += self.vff[fly, 2] * dt
        ex = self.target[:, 0] - self.p[:, 0]
        ey = self.target[:, 1] - self.p[:, 1]
        e = np.hypot(ex, ey)
        corr = np.where(e > 1e-9, _sqrt_ctrl(e, c["pos_p"], c["brake_max_mps2"]), 0.0)
        ux = np.where(e > 1e-9, ex / np.maximum(e, 1e-12), 0.0)
        uy = np.where(e > 1e-9, ey / np.maximum(e, 1e-12), 0.0)
        wx = self.vff[:, 0] + corr * ux
        wy = self.vff[:, 1] + corr * uy
        cap = np.where(self.has_vff, c.get("chase_speed_mps", c["autopilot_speed_mps"]), c["autopilot_speed_mps"])
        wx, wy = _clamp_rows(wx, wy, cap)
        kff = c.get("accel_ff_gain", 1.0)
        ax = kff * self.aff[:, 0] + c["vel_p"] * (wx - self.v[:, 0])
        ay = kff * self.aff[:, 1] + c["vel_p"] * (wy - self.v[:, 1])
        sp = np.hypot(self.v[:, 0], self.v[:, 1])
        m = sp > 1e-6
        vx_u = np.where(m, self.v[:, 0] / np.maximum(sp, 1e-12), 0.0)
        vy_u = np.where(m, self.v[:, 1] / np.maximum(sp, 1e-12), 0.0)
        along = ax * vx_u + ay * vy_u
        px, py = ax - along * vx_u, ay - along * vy_u
        along2 = np.minimum(along, c["accel_max_mps2"])
        ax = np.where(m, along2 * vx_u + px, ax)
        ay = np.where(m, along2 * vy_u + py, ay)
        ax, ay = _clamp_rows(ax, ay, c["brake_max_mps2"])
        jx, jy = _clamp_rows(ax - self.a[:, 0], ay - self.a[:, 1], c["jerk_max_mps3"] * dt)
        a0 = self.a.copy()
        self.a[A, 0] += jx[A]
        self.a[A, 1] += jy[A]
        v0 = self.v.copy()
        self.v[A, 0] += self.a[A, 0] * dt
        self.v[A, 1] += self.a[A, 1] * dt
        self.p[A, 0] += 0.5 * (v0[A, 0] + self.v[A, 0]) * dt
        self.p[A, 1] += 0.5 * (v0[A, 1] + self.v[A, 1]) * dt
        wz = np.where(landing, -np.nan_to_num(self.land_rate),
                      np.clip(self.vff[:, 2] + c["pos_p_z"] * (self.target[:, 2] - self.p[:, 2]),
                              -c["descent_max_mps"], c["climb_max_mps"]))
        dvz = np.clip(wz - self.v[:, 2], -c["accel_z_mps2"] * dt, c["accel_z_mps2"] * dt)
        vz0 = self.v[:, 2].copy()
        self.v[A, 2] += dvz[A]
        self.p[A, 2] += 0.5 * (vz0[A] + self.v[A, 2]) * dt
        low = A & (self.p[:, 2] < 0.19)
        self.p[low, 2] = 0.19
        self.v[low, 2] = np.maximum(0.0, self.v[low, 2])


def test_vec_ap(repo):
    import sys
    sys.path.insert(0, repo)
    from mission.settings import load_config
    from mission.tools.fake_autopilot import FakeAutopilot
    cfg = dict(load_config()["fake_drone"])
    rng = np.random.default_rng(0)
    N = 5
    P0 = rng.uniform(-50, 50, (N, 3)); P0[:, 2] = np.abs(P0[:, 2])
    S = [FakeAutopilot(list(p), cfg) for p in P0]
    V = VecAutopilot(P0, cfg)
    dt = cfg["physics_step_s"]
    for k in range(3000):
        if k % 5 == 0:
            T = rng.uniform(-60, 60, (N, 3)); T[:, 2] = np.abs(T[:, 2])
            Vf = rng.uniform(-8, 8, (N, 3)); Af = rng.uniform(-2, 2, (N, 2))
            for i in range(N):
                S[i].set_target(list(T[i]), list(Vf[i]), list(Af[i]))
            V.set_target(np.arange(N), T, Vf, Af)
        for i in range(N):
            S[i].step(dt)
        V.step(dt)
    err = max(np.max(np.abs(np.array(S[i].p) - V.p[i])) for i in range(N))
    return err


if __name__ == "__main__":
    import sys
    print("max |scalar - vector| position after 3000 steps:", test_vec_ap(sys.argv[1] if len(sys.argv) > 1 else "."))
