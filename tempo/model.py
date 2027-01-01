"""Learn an action curve from two consecutive attitude changes. No simulator imports."""

import numpy as np
from scipy.spatial.transform import Rotation

HALF = 0.05
CENTER = 0.85
LIMIT = 0.51
POWER = 1.8
REST = 0.40
ETA = 4.0e-6
NOISE = 0.0002


def exp(v):
    return Rotation.from_rotvec(v).as_matrix()


def log(Q):
    return Rotation.from_matrix(Q).as_rotvec()


def distance(A, B):
    return float(Rotation.from_matrix(A.T @ B).magnitude())


class Curve:
    def __init__(self, minus, plus, linear=False):
        self.u = log(minus.T @ plus) / (2 * HALF)
        self.rate = float(np.linalg.norm(self.u))
        self.valid = 6.42 <= self.rate <= 27.3
        self.axis = self.u / max(self.rate, 1.0e-12)
        self.B = np.eye(3) if linear else minus @ exp(self.u * HALF)

    def predict(self, x):
        return self.B @ exp(x * self.u)


def envelope(word, noise=NOISE, eta=ETA):
    # Lipschitz bound on log along the short arc, expansion from the nearer reading.
    side = sum(abs(abs(t) - HALF) / (2 * HALF) for _, t in word)
    return 2 * noise + (2 * noise + 2 * eta) * (len(word) + np.pi * side)


def predict(curves, word):
    T = np.eye(3)
    for j, x in word:
        T = T @ curves[j].predict(x)
    return T


def solve(curves, pair, T, m=4, seed=0, debt=None):
    """Solve in angle coordinates, closing each port's outstanding impulse."""
    seq = np.tile(pair, m)
    axes = np.array([curves[j].axis for j in seq])
    rates = np.array([curves[j].rate for j in seq])
    base = np.array([curves[j].B for j in seq])
    caps = LIMIT * rates

    debt = {} if debt is None else debt
    pay = np.array([debt.get(j, 0.0) for j in seq]) * rates / m

    def center(x):
        return x - np.tile(x.reshape(m, 2).mean(0), m)

    def residual(x):
        R = base @ exp(x[:, None] * axes)
        P = np.eye(3)
        cols = []
        for j, r in enumerate(R):
            P = P @ r
            cols.append(P @ axes[j])
        J = np.array(cols).T
        J -= np.tile(J.reshape(3, m, 2).mean(1), (1, m))
        return log(T @ P.T), J

    rng = np.random.default_rng(seed)
    scale = min(
        1.65, max(0.22, np.cbrt(np.linalg.norm(residual(np.zeros(len(seq)))[0])))
    )
    best = None
    for trial in range(6):
        if trial < 2:
            w = np.zeros(len(seq))
            w[:8] = [0.0, 1.0, 1.0, -1.0, 0.0, 1.0, -1.0, -1.0]
            x = w * ((-1) ** trial) * scale
        else:
            x = center(rng.normal(size=len(seq))) * (scale if trial < 4 else 1.35)
        x /= max(1.0, float(np.max(abs(x) / caps)) / 0.85)
        x = center(x) - pay
        err, J = residual(x)
        for _ in range(35):
            a = np.linalg.norm(err)
            if a < 1.0e-8:
                candidate = [
                    (int(j), float(t)) for j, t in zip(seq, x / rates, strict=True)
                ]
                key = np.linalg.norm(x / rates)
                if best is None or key < best[0]:
                    best = key, candidate
                break
            dx = J.T @ np.linalg.solve(J @ J.T + 1.0e-7 * np.eye(3), err)
            for step in (1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125):
                y = center(x + step * dx) - pay
                if np.any(abs(y) > caps):
                    continue
                v, D = residual(y)
                if np.linalg.norm(v) < a:
                    x, err, J = y, v, D
                    break
            else:
                break
        if trial >= 1 and best is not None:
            return best[1]
    return None


def plan(curves, pair, T, debt=None):
    for m in (4, 6, 8):
        w = solve(curves, pair, T, m, debt=debt)
        if w is not None:
            return w
    return None
