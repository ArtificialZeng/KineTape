"""Short corrections. Start from a retraced path scaled to the cube root of the gap."""

from itertools import product

import numpy as np
from scipy.spatial.transform import Rotation

from .policy import STOP, angle, gate


def solve(x, axes, Q):
    def zero(w):
        z = w.reshape(4, 2)
        return (z - z.mean(axis=0)).ravel()

    def residual(y):
        T = Rotation.from_rotvec(y[:, None] * axes).as_matrix()
        acc = np.eye(3)
        J = []
        for axis, A in zip(axes, T, strict=True):
            J.append(acc @ axis)
            acc = acc @ A
        J = np.array(J).T
        J = J - np.tile(J.reshape(3, 4, 2).mean(1), (1, 4))
        r = Rotation.from_matrix(Q @ acc.T).as_rotvec()
        return r, J

    r, J = residual(x)
    for _ in range(28):
        if np.linalg.norm(r) < 1e-10:
            break
        dx = np.linalg.lstsq(J, r, rcond=1.0e-10)[0]
        for a in (1.0, 0.5, 0.25, 0.125, 0.0625):
            y = zero(x + a * dx)
            v, D = residual(y)
            if np.linalg.norm(v) < np.linalg.norm(r):
                x, r, J = y, v, D
                break
        else:
            return None
    if np.linalg.norm(r) > 1e-8:
        return None
    return x


def short(i, j, Q, columns):
    ports = np.array([i, j] * 4)
    mags = np.linalg.norm(columns[ports], axis=1)
    if min(mags) < 0.65:
        return []
    axes = columns[ports] / mags[:, None]
    if abs(axes[0] @ axes[1]) > 0.90:
        return []
    gap = Rotation.from_matrix(Q).magnitude()
    h = np.cbrt(gap / np.linalg.norm(np.cross(*axes[:2])))
    seed = np.array([0.0, 1.0, 1.0, -1.0, 0.0, 1.0, -1.0, -1.0]) * h
    candidates = []
    for scale in (1.0, -1.0, 1.65, -1.65, 2.4, -2.4):
        x = solve(scale * seed, axes, Q)
        if x is not None and abs(x / mags).max() < 5:
            candidates.append(x)
        if len(candidates) >= 2:
            break
    if not candidates:
        return gate(i, j, Q, columns)
    best = min(candidates, key=np.linalg.norm)
    return [(int(k), float(z)) for k, z in zip(ports, best / mags, strict=True)]


def refine(goal, columns, node, reading, small=True):
    """Take the measured residual and re-use the same possible pairs once."""
    Q = reading.T @ goal
    if angle(Q) <= STOP:
        return []
    fn = short if small else gate
    return [
        p for i, j in product(node["left"], node["right"]) for p in fn(i, j, Q, columns)
    ]
