"""A pose relative to gravity and the two approach chords, without a compass."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from plumb.algebra import moving
from tare.goal import ANGLE, TOL


def frame(up, points):
    last = points[0] - points[1]
    prev = points[1] - points[2]
    x = last - up * (last @ up)
    if np.linalg.norm(x) < 1e-9:
        raise ValueError("vertical approach")
    x /= np.linalg.norm(x)
    y = np.cross(up, x)
    if abs(y @ prev) < 1.0e-10:
        raise ValueError("no approach bend")
    return np.column_stack([x, y * np.sign(y @ prev), up])


@dataclass
class Request:
    approach: np.ndarray
    delta: np.ndarray
    rotation: np.ndarray

    def target(self, f):
        a, b, c = [moving(f, q[f.order]) for q in self.approach]
        E = frame(f.up, [a[0], b[0], c[0]])
        return a[0] + E @ self.delta, E @ self.rotation @ E.T @ a[1]


def residual(f, q, task):
    d, T = task.target(f)
    y, S = moving(f, q[f.order])
    return np.r_[y - d, Rotation.from_matrix(S @ T.T).as_rotvec()]


def command(f, task):
    d, T = task.target(f)
    o = f.order

    def res(q):
        y, S = moving(f, q)
        return np.r_[y - d, (TOL / ANGLE) * Rotation.from_matrix(S @ T.T).as_rotvec()]

    x = task.approach[0, o]
    J = np.vstack([f.P.T, (TOL / ANGLE) * f.W.T])
    v = np.linalg.svd(J)[2][-1]
    y = x - np.linalg.pinv(J, rcond=0.045) @ res(x)

    def fit(a):
        p = np.clip(a, -0.49, 0.49)
        sol = least_squares(res, p, bounds=(-0.5, 0.5), gtol=1.0e-10, max_nfev=52)
        return max(
            np.linalg.norm(sol.fun[:3]), np.linalg.norm(sol.fun[3:])
        ) + 0.00025 * np.linalg.norm(sol.x), sol.x

    z = [fit(y + a * v) for a in [-0.55, 0.55, 0.0]]
    _, best = min(z, key=lambda v: v[0])
    q = task.approach[0].copy()
    q[o] = best
    return q
