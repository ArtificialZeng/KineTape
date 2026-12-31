"""Infer a moving object's potential landing positions from joint packets."""

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import linprog

from glide.drive import DT, LIMIT
from glide.dynamics import regressor
from sweep.weak import difference
from transport.motion import transform

from .policy import TOL, Motion, geometry, posture, vertical

WINDOW = 320
CLOCK = (0.52, 0.61, 0.70, 0.79, 0.88, 0.97, 1.06)
DURATION = 1.84
EPS = 0.0025
LIMITS = [(0.5, 5.0), (-0.18, 0.18), (-0.18, 0.18), (0.0, 0.05)] + [(-0.08, 0.08)] * 6


def observations(body, tip, theta, Q, U):
    q, v, a = difference(Q)
    Y = regressor(body, q, v, a)
    z = Y[:, :, 10 * (tip - 1) : 10 * tip] @ transform(body.start.p[tip])
    y = U[1:] - Y @ theta
    width = len(q) - 128
    w = np.sin(np.pi * (np.arange(width) + 0.5) / width) ** 4
    w /= w.sum()

    def average(A):
        return np.concatenate(
            [np.tensordot(w, A[j : j + width], axes=1) for j in (0, 32, 64, 96, 128)]
        )

    return average(z), average(y)


@dataclass
class Choice:
    status: str
    offset: np.ndarray | None = None
    radius: float | None = None
    change: float | None = None
    bounds: np.ndarray | None = None


def decide(z, y, original, eps=EPS):
    # Unknowns are inverse mass and nine normalized moments at the tray marker.
    A = np.column_stack([y, -z[:, 1:]])
    H = np.vstack([A, -A])
    H[:, 0] -= eps
    b = np.r_[z[:, 0], -z[:, 0]]

    edges = []
    for axis in (1, 2):
        c = np.eye(10)[axis]
        vals = []
        for sign in (1, -1):
            res = linprog(sign * c, A_ub=H, b_ub=b, bounds=LIMITS, method="highs")
            if res.status == 2:
                return Choice("inconsistent")
            if not res.success:
                raise ValueError("LP failure")
            vals.append(res.x[axis])
        edges.append(vals)
    edges = np.array(edges)
    center = edges.mean(axis=1)
    radius = float(np.linalg.norm(edges[:, 1] - edges[:, 0]) / 2)
    change = float(np.linalg.norm(center - original))
    if change + radius <= TOL:
        action = "keep"
    elif radius <= 0.8 * TOL:
        action = "correct"
    else:
        action = "ambiguous"
    return Choice(action, center, radius, change, edges)


def adjust(body, tip, theta, nominal, at, goal, first, local):
    # Follow the original moving path, smoothly changing which point lands
    # at the destination. No arm or object state is reset.
    count = round(DURATION / DT) - at
    knots = np.linspace(0, count, 17).round().astype(int)
    data = []
    support = []
    original = nominal.q[at:]
    p_end, R_end = body.forward(original[-1])[:2]
    old_land = p_end[tip] + R_end[tip] @ np.r_[local, 0.0]
    for k in knots:
        x = k / count
        blend = x**3 * (10 + x * (-15 + 6 * x))
        q = original[k]
        p, R, _, _ = geometry(body, tip, q)
        current = p + R @ np.r_[local, 0.0]
        target = current + blend * (goal - old_land)
        v = posture(body, tip, q, target, local)
        data.append(v - q)
        _, R, J, W = geometry(body, tip, v)
        support.append(first.mass * vertical(J, W) @ np.r_[1.0, R[:2, :2] @ local])
    step = np.r_[np.arange(count + 1), count]
    d = CubicSpline(knots, data, bc_type="clamped")(step)
    Q = original + d
    if np.max(abs(Q)) > 0.94:
        raise ValueError("correction excursion")
    V = np.vstack([nominal.v[at], np.diff(Q, axis=0) / DT])
    Y = regressor(body, Q, V, np.diff(V, axis=0, append=V[-1:]) / DT)
    U = Y @ theta + CubicSpline(knots, support)(step)
    if not np.isfinite(U).all() or np.max(abs(U)) > LIMIT:
        raise ValueError("correction effort")
    return Motion(Q, V, U)


def least_squares_point(z, y):
    return point_fit(z, y)[0]


def point_fit(z, y):
    from scipy.optimize import lsq_linear

    H = np.column_stack([y, -z[:, 1:]])
    out = lsq_linear(
        H, z[:, 0], bounds=np.array(LIMITS).T, method="bvls", tol=1e-11, max_iter=100
    )
    if not out.success:
        raise ValueError("point fit")
    return out.x[1:3], float(np.max(abs(out.fun)) / out.x[0])
