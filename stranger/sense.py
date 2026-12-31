"""Recover screw incidence from measured motion, without a candidate graph."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Limits:
    rho: float = 2.0e-6  # Euclidean marker position radius in m
    alpha: float = 1.0e-6  # geodesic orientation radius in rad
    meter: float = 0.00020  # additive current error in motor effort units
    hold: float = 0.00025  # operating assumption including settling
    force: float = 0.019  # task tolerance on nominal holding effort
    reach: float = 0.002  # task tolerance in m


@dataclass
class Frame:
    q: np.ndarray
    R: np.ndarray
    p: np.ndarray
    u: np.ndarray | None


def norm(a):
    return np.linalg.norm(a, axis=-1)


def dot(r, v):
    return (r @ v[..., None])[..., 0]


def inv(r):
    return r.swapaxes(-1, -2)


def log_translation(w, t):
    a = norm(w)[..., None]
    c = np.full_like(a, 1.0 / 12)
    valid = a > 0.0001
    x = a[valid] * 0.5
    c[valid] = (1 - x / np.tan(x)) / (4 * x * x)
    return t - 0.5 * np.cross(w, t) + c * np.cross(w, np.cross(w, t))


def displacement(f0, f):
    r = f.R @ inv(f0.R)
    return r, f.p - dot(r, f0.p)


def detect(f0, history, lim, *, min_travel=0.005):
    """A candidate is rejected only if the measured projections rule it out."""
    n = len(f0.q)
    i, j = np.triu_indices(n + 1, 1)
    logs = []
    bounds = []
    for f in history:
        r, t = displacement(f0, f)
        rr = inv(r[i]) @ r[j]
        tt = dot(inv(r[i]), t[j] - t[i])
        w = Rotation.from_matrix(rr).as_rotvec()
        v = log_translation(w, tt)
        dt = 4 * lim.rho + 2 * lim.alpha * (norm(f0.p[i]) + norm(f0.p[j]) + norm(tt))
        dw = 8 * lim.alpha + 1e-12
        dv = 1.25 * (dt + 0.5 * dw * norm(v)) + 1e-12
        logs.append(np.c_[w, v])
        bounds.append(np.c_[np.full(len(i), dw), dv])
    logs = np.array(logs)
    radii = np.linalg.norm(bounds, axis=0)
    q = np.stack([f.q for f in history])
    speed = np.linalg.norm(q, axis=0)
    if np.min(speed) < min_travel:
        return None, {"reason": "small encoder travel"}
    # Fit each entire trajectory, one scalar input at a time.
    coef = np.einsum("spc,sm->mpc", logs, q) / speed[:, None, None] ** 2
    err = logs[:, None] - q[:, :, None, None] * coef[None]
    rw = np.linalg.norm(err[..., :3], axis=(0, 3))
    rv = np.linalg.norm(err[..., 3:], axis=(0, 3))
    fit = (rw <= radii[:, 0]) & (rv <= radii[:, 1])
    # True angular speed per port is either 0 or in [0.6,1.4].
    a = norm(coef[:, :, :3])
    dr = radii[None, :, 0] / speed[:, None]
    hinge = (a + dr >= 0.6) & (a - dr <= 1.4)
    slide = a <= dr
    valid = fit & (hinge | slide)
    stats = {"hypotheses": int(valid.sum()), "by_port": valid.sum(1).tolist()}
    if np.any(valid.sum(1) != 1):
        return None, stats
    tree = [[] for _ in range(n + 1)]
    for m, k in enumerate(valid.argmax(1)):
        if hinge[m, k] and slide[m, k]:
            return None, stats
        for x, y, sign in [(i[k], j[k], 1), (j[k], i[k], -1)]:
            tree[x].append((int(y), m, sign, k))
    seen = [0]
    edges = []
    for x in seen:
        for y, m, sign, k in tree[x]:
            if y in seen:
                continue
            seen.append(y)
            z = sign * coef[m, k]
            w, v = z[:3].copy(), z[3:].copy()
            ew, ev = radii[k] / speed[m]
            if hinge[m, k]:
                # Enforce zero pitch. Charge the projection in the radius.
                parallel = w * (w @ v) / (w @ w)
                v -= parallel
                ev += norm(parallel)
                kind = "R"
            else:
                w[:] = 0.0
                ew = 0.0
                kind = "P"
            edges.append((x, y, m, kind, w, v, ew, ev))
    if len(edges) != n:
        return None, stats
    return Body(f0, edges, lim), stats


class Body:
    def __init__(self, f0, edges, lim):
        self.start = f0
        self.edges = edges
        self.n = len(edges)
        self.lim = lim
        self.desc = np.zeros((self.n, self.n + 1))
        self.gains = np.zeros(self.n)
        for i, j, m, k, w, v, _, _ in edges:
            self.desc[:, j] = self.desc[:, i]
            self.desc[m, j] = 1.0
            self.gains[m] = norm(w if k == "R" else v)
        self.labels = [e[:4] for e in edges]
        self.w = np.array([e[4] for e in edges])
        self.v = np.array([e[5] for e in edges])
        self.motors = [e[2] for e in edges]

    def forward(self, q):
        u = q[self.motors, None]
        w = self.w * u
        v = self.v * u
        a = norm(w)[:, None]
        s = np.maximum(a, 1e-5)
        dR = Rotation.from_rotvec(w).as_matrix()
        dt = (
            v
            + (0.5 * np.sinc(a / (2 * np.pi)) ** 2) * np.cross(w, v)
            + ((s - np.sin(s)) / s**3) * np.cross(w, np.cross(w, v))
        )
        R = np.empty((self.n + 1, 3, 3))
        R[0] = np.eye(3)
        t = np.zeros((self.n + 1, 3))
        er = np.zeros(self.n + 1)
        et = er.copy()
        for index, (i, j, m, k, om, vel, ew, ev) in enumerate(self.edges):
            R[j] = R[i] @ dR[index]
            t[j] = t[i] + R[i] @ dt[index]
            er[j] = er[i] + abs(q[m]) * ew
            et[j] = (
                et[i]
                + er[i] * norm(dt[index])
                + abs(q[m]) * ev
                + 0.5 * q[m] ** 2 * ew * norm(vel)
            )
        p = t + dot(R, self.start.p)
        ep = self.lim.rho + et + er * norm(self.start.p)
        ep[0] = 0.0
        return p, R, t, ep, er, et

    def measure(self, f):
        r, t = displacement(self.start, f)
        ep = np.full(self.n + 1, self.lim.rho)
        er = np.full(self.n + 1, 2 * self.lim.alpha)
        et = 2 * ep + er * norm(self.start.p)
        ep[0] = er[0] = et[0] = 0.0
        return f.p, r, t, ep, er, et

    def jacobian(self, state):
        p, r, t, ep, er, et = state
        J = np.zeros((self.n + 1, 3, self.n))
        err = np.zeros((self.n, self.n + 1))
        for i, j, m, k, w, v, ew, ev in self.edges:
            y = (p - t[i]) @ r[i]
            rel = v + np.cross(w, y)
            J[:, :, m] = (rel @ r[i].T) * self.desc[m, :, None]
            dy = ep + et[i] + er[i] * norm(y)
            err[m] = (
                ev + ew * (norm(y) + dy) + norm(w) * dy + er[i] * norm(rel)
            ) * self.desc[m]
        return J, err

    def forces(self, q, state):
        jac, err = self.jacobian(state)
        A = np.c_[9.81 * jac[1:, 2].T, np.diag(q)]
        b = 9.81 * 0.26 * err[:, 1:].sum(axis=1)
        return A, b
