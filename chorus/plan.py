"""Synthesize one bounded tape for the healthy and masked drives."""

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from chord.metric import inertia
from chord.world import predict
from drift.control import state

from .tangent import filtered, jacobian


def basis(knots, period, rise, length):
    if not (0 < rise <= period and period * (knots - 1) + rise < length):
        raise ValueError("Invalid knot schedule")
    t = np.clip((np.arange(length)[:, None] - np.arange(knots) * period) / rise, 0, 1)
    B = t * t * (3 - 2 * t)
    B[:, :-1] -= B[:, 1:]
    return B


def initial(body, prior, u, raw, goal):
    model, z, d, _ = body
    world, q, R, v, a, base = state(body, prior, u, raw, {"port": -1, "mode": "normal"})
    H = inertia(model, z, q[None])[0, :3]
    omega = -np.linalg.solve(H[:, :3], H[:, 3:] @ v)
    return world, (q, omega, v, a), d, base, R.T @ goal


class Problem:
    def __init__(
        self,
        start,
        knots=8,
        period=50,
        rise=20,
        stride=10,
        indices=(500, 550, 600),
        closed=False,
    ):
        if (
            stride < 2
            or stride % 2
            or any(i % stride or i <= 0 for i in indices)
            or sorted(set(indices)) != list(indices)
        ):
            raise ValueError("Invalid tangent sampling")
        self.world, self.initial, self.d, self.base, self.target = start
        self.B = basis(knots, period, rise, indices[-1])
        if closed:
            self.B = self.B[:, :-1]
        self.delta = filtered(self.B, self.d, stride)
        self.stride = stride
        self.indices = list(indices)
        self.n = len(self.base)
        self.mask = np.vstack((np.ones(self.n), 1.0 - np.eye(self.n)))
        self.calls = 0

    def command(self, x):
        return self.base + self.B @ (x.reshape(-1, self.n) - self.base)

    def evaluate(self, x):
        u = self.command(x)
        traj = []
        for m in self.mask:
            t = self.base + (u - self.base) * m
            traj.append(predict(self.world, t, *self.initial))
            self.calls += 1
        T = np.stack([a[1][self.indices] for a in traj])
        res = Rotation.from_matrix(T.reshape(-1, 3, 3) @ self.target.T).as_rotvec()
        return res.ravel(), traj

    def derivative(self, x, traj):
        u = self.command(x)
        J = []
        for m, z in zip(self.mask, traj):
            t = self.base + (u - self.base) * m
            G = jacobian(
                self.world,
                t,
                self.d,
                self.initial[-1],
                z,
                self.delta,
                self.indices,
                self.stride,
            )
            J.append(G * np.tile(m, len(self.B[0])))
        return np.vstack(J).reshape(-1, len(x))


def solve(p, seed=144, ampl=0.46, maxiter=26):
    x = np.random.default_rng(seed).uniform(-ampl, ampl, (len(p.B[0]), p.n))
    if p.B[-1].sum() > 0.5:
        x[-1] = p.base
    x = x.ravel()
    r, traj = p.evaluate(x)
    track = []
    lam = 0.006
    for _ in range(maxiter):
        cost = np.linalg.norm(r)
        peak = np.linalg.norm(r.reshape(-1, 3), axis=1).max()
        track.append([cost, peak, lam, p.calls])
        if peak < 0.00065:
            break
        J = p.derivative(x, traj)
        for _ in range(6):
            dx = lsq_linear(
                np.vstack((J, lam * np.eye(len(x)))),
                np.r_[-r, np.zeros(len(x))],
                bounds=(-0.84 - x, 0.84 - x),
                method="bvls",
            ).x
            y = np.clip(x + dx, -0.84, 0.84)
            d, z = p.evaluate(y)
            ratio = (cost - np.linalg.norm(d)) / max(
                1.0e-12, cost - np.linalg.norm(r + J @ dx)
            )
            if ratio > 0.02:
                x, r, traj = y, d, z
                lam = max(
                    0.0002,
                    lam * (0.56 if ratio > 0.8 else (1.5 if ratio < 0.28 else 0.95)),
                )
                break
            lam *= 2.7
        else:
            break
    return x, r, traj, track


def sensors(arr):
    return arr[:, 6:12], arr[:, 12:16], arr[:, 16:19]


def prepare(data, goal):
    from drift.identify import fit

    s = data["survey"]
    body = fit(sensors(s), s[:, :6])
    v = data["approach"]
    start = initial(body, s[-1, :6], v[:, :6], sensors(v), goal)
    return start, body[0][0]


def design(start, closed, nominal=False):
    if closed:
        p = Problem(
            start, knots=26, period=70, rise=25, indices=(2300, 2350, 2400), closed=True
        )
    else:
        p = Problem(start, knots=11, period=40, rise=14)
    if nominal:
        p.mask = p.mask[:1]
    best = None
    paths = []
    for seed, ampl in [(56, 0.53), (79, 0.74)]:
        x, err, trajectories, track = solve(p, seed, ampl, maxiter=34)
        peak = np.max(np.linalg.norm(err.reshape(-1, 3), axis=1))
        paths.append(track)
        if best is None or peak < best[0]:
            best = peak, x, trajectories
        if best[0] < np.deg2rad(0.16):
            break
    peak, x, trajectories = best
    return (
        p,
        x,
        trajectories,
        {"predicted": np.rad2deg(peak), "calls": p.calls, "history": paths},
    )
