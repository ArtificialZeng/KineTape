"""No simulator input. All distances are in metres and all port angles in radians."""

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline

from glide.drive import DT, LIMIT
from glide.dynamics import regressor
from orbit.identify import discover
from sweep.weak import Windowed, difference

G = 9.81
EPS = 0.002
TOL = 0.005


@dataclass
class Estimate:
    point: np.ndarray
    mass: float
    local: np.ndarray
    radius: float
    residual: float
    change: float


@dataclass
class Motion:
    q: np.ndarray
    v: np.ndarray
    u: np.ndarray

    def action(self, i, q, last):
        j = min(i, len(self.u) - 1)
        return np.clip(
            self.u[j] + 5300 * (self.q[j] - q) + 165 * (self.v[j] - (q - last) / DT),
            -LIMIT,
            LIMIT,
        )


def geometry(body, tip, q):
    p, R, t, *_ = body.forward(q)
    W = np.zeros((3, body.n))
    J = W.copy()
    for i, _, m, _, axis, shift, *_ in body.edges:
        if body.desc[m, tip]:
            W[:, m] = R[i] @ axis
            J[:, m] = R[i] @ shift
            J[:, m] += np.cross(W[:, m], p[tip] - t[i])
    return p[tip], R[tip], J, W


def vertical(J, W):
    return G * np.stack([J[2], -W[1], W[0]], axis=1)


def locate(body, tip, theta, Q, U):
    # Weight complete inverse dynamics rows. Differencing only after
    # averaging q would discard the nonlinear terms in the arm.
    q, v, a = difference(Q)
    net = U[1:] - regressor(body, q, v, a) @ theta
    t = (np.arange(len(q)) + 0.5) / len(q)
    weight = np.sin(np.pi * t) ** 4

    def solve(w):
        w = w / w.sum()
        xyz, R, J, W = geometry(body, tip, w @ q)
        H = vertical(J, W)
        b = w @ net
        A = np.linalg.pinv(H)
        z = A @ b
        mass = z[0]
        defect = float(np.max(np.abs(b - H @ z)))
        if mass <= 0.07 or not np.isfinite(z).all() or np.linalg.matrix_rank(H) < 3:
            raise ValueError("load unobservable")
        offset = z[1:] / mass
        eps = EPS + defect
        # Conditional enclosure if the unknown net residual per row is <= eps.
        low = mass - eps * np.linalg.norm(A[0], 1)
        if low <= 0:
            raise ValueError("mass interval reaches zero")
        B = A[1:] - np.outer(offset, A[0])
        bound = eps * np.linalg.norm(np.linalg.norm(B, ord=1, axis=1)) / low
        return xyz[:2] + offset, mass, R[:2, :2].T @ offset, bound, defect

    point, mass, local, radius, residual = solve(weight)
    h = np.sin(np.pi * 2 * t) ** 4
    before = solve(h * (t < 0.5))[0]
    after = solve(h * (t >= 0.5))[0]
    return Estimate(
        point, mass, local, radius, residual, float(np.linalg.norm(before - after))
    )


def posture(body, tip, q, goal, offset):
    q = q.copy()
    for _ in range(30):
        p, R, J, W = geometry(body, tip, q)
        r = R @ np.r_[offset, 0.0]
        z = R[:, 2]
        error = np.r_[p + r - goal, 0.25 * z[:2]]
        if np.linalg.norm(error) < 2e-7 and z[2] > 0:
            return q
        jac = np.vstack([J + np.cross(W.T, r).T, 0.25 * np.cross(W.T, z).T[:2]])
        delta = jac.T @ np.linalg.solve(jac @ jac.T + 2e-6 * np.eye(5), error)
        q -= delta * min(1.0, 0.15 / max(np.max(abs(delta)), 1e-10))
    raise ValueError("unreachable level pose")


def path(body, tip, theta, q0, goal, duration, estimate=None, v0=None):
    n = round(duration / DT)
    s = np.linspace(0, 1, n + 1)[:, None]
    phase = s**3 * (10 + s * (-15 + 6 * s))
    local = np.zeros(2) if estimate is None else estimate.local
    if estimate is None:
        end = posture(body, tip, np.zeros(body.n), goal, local)
        Q = q0 + phase * (end - q0) + duration * s * (1 - s) ** 3 * (1 + 3 * s) * v0
        load = 0.0
    else:
        start = np.r_[estimate.point, body.forward(q0)[0][tip, 2]]
        levels = np.linspace(0, 1, 13)
        knots = []
        supports = []
        q = q0
        for x in levels:
            q = posture(body, tip, q, start + x * (goal - start), local)
            knots.append(q)
            _, R, J, W = geometry(body, tip, q)
            supports.append(
                vertical(J, W) @ np.r_[1.0, R[:2, :2] @ local] * estimate.mass
            )
        Q = CubicSpline(levels, knots)(phase[:, 0])
        load = CubicSpline(levels, supports)(np.r_[phase[:, 0], 1.0])
        # Retain small physical pose mismatch at the start for a smooth handoff.
        Q += (q0 - Q[0]) * (1 - phase)
    if np.max(abs(Q)) > 0.94:
        raise ValueError("coordinate bound")
    Q = np.vstack([Q, Q[-1]])
    V = np.vstack([v0 if v0 is not None else np.zeros(body.n), np.diff(Q, axis=0) / DT])
    a = np.diff(V, axis=0, append=V[-1:]) / DT
    u = regressor(body, Q, V, a) @ theta + load
    if not np.isfinite(u).all() or np.max(np.abs(u)) > LIMIT:
        raise ValueError("drive bound")
    return Motion(Q, V, u)


def discover_arm(packet):
    body, ids, tip, _, fit = discover(
        [packet[f"cloud{j}"] for j in range(len(packet["views"]))],
        packet["views"],
        int(packet["target"]),
        5e-6,
    )
    if fit > 2.51e-5:
        raise ValueError("geometry fit")
    Q = packet["q"]
    U = packet["u"]
    model = Windowed(body, Q, U)
    v = model.terminal(Q, U)
    return (
        body,
        ids,
        tip,
        model.theta,
        path(body, tip, model.theta, Q[-1], packet["pickup"], 0.75, v0=v),
    )
