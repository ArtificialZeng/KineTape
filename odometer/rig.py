"""Evaluator only. Rigid link coordinates are smooth functions of motor travel."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from plumb.rig import Machine
from tare.blind import HiddenServo
from unfold.task import frame


@dataclass
class Gear:
    ports: np.ndarray
    offset: np.ndarray
    width: np.ndarray
    amplitude: np.ndarray
    second: object = None

    def at(self, x):
        """Return position, speed ratio and its derivative for C2 variable transmissions."""
        z = np.abs(x)
        a = (z - self.offset) / self.width
        t = np.clip(a, 0, 1)
        lift = self.width * (t**3 * (1 - t / 2) + np.maximum(0, a - 1))
        values = (
            x + np.sign(x) * self.amplitude * lift,
            1 + self.amplitude * t**2 * (3 - 2 * t),
            np.sign(x) * self.amplitude * (6 * t * (1 - t)) / self.width,
        )

        if self.second is None:
            return values
        y, d, e = self.second.at(x)
        return values[0] + (y - x), values[1] + (d - 1), values[2] + e

    def image(self, q):
        v = np.array(q)
        v[..., self.ports] = self.at(v[..., self.ports])[0]
        return v


class Transmission(HiddenServo):
    """Independent reduction of MuJoCo's full equations in nonlinear motor coordinates."""

    def install(self, gear):
        self.gear = gear
        return self

    def step(self, ref):
        d, r = self.drive, self.r
        x, v = d.q, d.v
        self.states.append(x.copy())
        self.commands.append(ref.copy())
        pos, ratio, slope = self.gear.at(x[self.gear.ports])
        q = x.copy()
        q[self.gear.ports] = pos
        J = r.map.copy()
        J[:, self.gear.ports] *= ratio
        w = r.map[:, self.gear.ports] @ (slope * v[self.gear.ports] ** 2)
        d.d.qpos[:] = r.map @ q
        d.d.qvel[:] = J @ v
        mj.mj_forward(d.m, d.d)
        mj.mj_fullM(d.m, d.d, d.raw)
        M = J.T @ d.raw @ J + np.diag(r.armature)
        b = J.T @ (d.d.qfrc_bias + d.raw @ w) + r.viscous * v
        dt = d.dt
        rhs = M @ v + dt * (self.kp * (ref - x) - b)
        M.flat[:: r.n + 1] += dt * self.kd + self.kp * dt**2
        d.v = np.linalg.solve(M, rhs)
        d.q = x + dt * d.v
        self.clock += 1
        return np.stack([x, v, np.zeros_like(x)])


def fork(s, gear):
    sim = Transmission.__new__(Transmission)
    sim.__dict__.update(s.fork().__dict__)
    return sim.install(gear)


def spins(r):
    return r.path[r.kind[r.path] != 1]


def draw(start, count):
    seeds = []
    for n in range(start, start + 10000):
        r = Machine(n, 6)
        ids = spins(r)
        if len(ids) != 3:
            continue

        def volume(A):
            return abs(np.linalg.det(A / np.linalg.norm(A, axis=1)[:, None]))

        if volume(r.W[ids]) >= 0.4 and volume(r.V[r.path[r.kind[r.path] == 1]]) >= 0.18:
            seeds.append(n)
        if len(seeds) == count:
            return seeds
    raise ValueError("no cohort")


def experiment(r, approach, seed, varied=False):
    rng = np.random.default_rng(seed + 245915)
    ids = r.path[:-1]
    j = int(rng.choice(ids)) if varied else spins(r)[1]
    a = rng.uniform(0.045, 0.057, len(ids))
    w = rng.uniform(0.080, 0.118, len(ids))
    mag = rng.uniform(0.33, 0.46, len(ids))
    random = rng.choice([-1, 0, 1], p=[0.24, 0.52, 0.24], size=len(ids))

    if varied:
        late = rng.uniform(0.118, 0.164, len(ids))
        duration = rng.uniform(0.09, 0.15, len(ids))

    def gear(sign):
        amps = np.where(ids == j, sign, random) * mag
        if varied:
            later = Gear(ids, late, duration, -0.32 * amps)
            return Gear(ids, a, w, 0.68 * amps, later)
        return Gear(ids, a, w, amps)

    target = rng.uniform(-0.124, 0.124, r.n)
    target[j] = rng.choice([-1, 1]) * rng.uniform(0.193, 0.235)
    p, T = r.pose(approach[0])
    E = frame(np.array([0.0, 0.0, 1.0]), [r.pose(q)[0] for q in approach])
    y, U = r.pose(target)
    return (gear(-1), gear(1)), target, E.T @ (y - p), E.T @ U @ T.T @ E, int(j)


def bound(r, target, gear, limit=0.5, steps=8192):
    """Lower bound in degrees on the better of all worst-twin orientation errors."""
    a, j, b = spins(r)
    u = r.W[a] / np.linalg.norm(r.W[a])
    v = r.W[b] / np.linalg.norm(r.W[b])
    m = r.W[j]
    mid = np.flatnonzero(gear[0].ports == j)[0]

    def polar(s):
        v2 = Rotation.from_rotvec(np.asarray(s)[..., None] * m).apply(v)
        return np.arctan2(np.linalg.norm(np.cross(u, v2), axis=-1), v2 @ u)

    y = polar(target[j])
    x = np.linspace(-limit, limit, steps + 1)
    residuals = []
    for g in gear:
        s = g.at(x[:, None])[0][:, mid]
        residuals.append(abs(polar(s) - y))
    lip = np.linalg.norm(m) * (1 + max(g.amplitude[mid] for g in gear))
    margin = min(np.maximum(*residuals)) - lip * limit / steps - 1e-11
    return float(np.rad2deg(max(0.0, margin)))
