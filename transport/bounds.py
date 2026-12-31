"""Sharp nominal torque intervals over all supported payload mass distributions."""

import numpy as np

from glide.dynamics import regressor
from moment.compact import basis


def symmetric(z):
    x, y, w, u, v, r = np.moveaxis(z, -1, 0)
    y2 = np.sqrt(2.0)
    return np.stack(
        [x, u / y2, r / y2, u / y2, y, v / y2, r / y2, v / y2, w], axis=-1
    ).reshape((*z.shape[:-1], 3, 3))


def pack(M):
    return np.stack(
        [
            M[..., 0, 0],
            M[..., 1, 1],
            M[..., 2, 2],
            np.sqrt(2) * M[..., 0, 1],
            np.sqrt(2) * M[..., 1, 2],
            np.sqrt(2) * M[..., 0, 2],
        ],
        axis=-1,
    )


class Family:
    """Mass-normalized centered second moments in axes aligned to the first turn."""

    def __init__(self, load, axis, radius=0.52):
        self.mass = m = load[0]
        if m <= 0:
            raise ValueError("non-positive mass")
        c = self.c = load[1:4] / m
        J = symmetric(load[4:]) / m
        a = axis / np.linalg.norm(axis)
        self.Q = Q = np.vstack([basis(a), a])
        self.S = Q @ (0.5 * np.trace(J) * np.eye(3) - J - np.outer(c, c)) @ Q.T
        self.t = t = np.trace(self.S[:2, :2])
        self.b = b = self.S[:2, 2]
        self.hi = radius**2 - c @ c - t
        if t <= 0 or self.hi <= 0:
            raise ValueError("outside positive interior")
        self.lo = b @ b / t
        if self.lo > self.hi:
            raise ValueError("incompatible moments")

    def maximize(self, C, witness=False):
        # C is the coefficient of centered second moments in the aligned frame.
        A = C[..., :2, :2]
        d = C[..., 2, 2]
        b = self.b
        lam = 0.5 * (
            A[..., 0, 0]
            + A[..., 1, 1]
            + np.hypot(A[..., 0, 0] - A[..., 1, 1], 2 * A[..., 0, 1])
        )
        gamma = np.maximum(lam * (b @ b) - (A @ b) @ b, 0.0)
        # d*s - gamma/s is concave. With b=0 the 0/0 term is defined as 0.
        z = np.sqrt(gamma / np.where(d < 0, -d, 1.0))
        s = np.clip(np.where(d < 0, z, self.hi), self.lo, self.hi)
        inv = 1 / np.where(s > 0, s, 1.0)
        value = lam * self.t + d * s - gamma * inv + 2 * (C[..., 2, :2] @ b)
        if not witness:
            return value
        h = np.linalg.eigh(A)[1][:, -1]
        S = self.S.copy()
        S[2, 2] = s
        S[:2, :2] = np.outer(b, b) * inv + (self.t - b @ b * inv) * np.outer(h, h)
        M = self.Q.T @ S @ self.Q + np.outer(self.c, self.c)
        return value, np.r_[
            self.mass, self.mass * self.c, self.mass * pack(np.trace(M) * np.eye(3) - M)
        ]

    def coefficients(self, rows):
        B = symmetric(rows[..., 4:])
        C = self.mass * (
            np.trace(B, axis1=-2, axis2=-1)[..., None, None] * np.eye(3) - B
        )
        return self.Q @ C @ self.Q.T

    def intervals(self, rows):
        C = self.coefficients(rows)
        center = np.sum(C * self.S, axis=(-2, -1))
        return -self.maximize(-C) - center, self.maximize(C) - center


def audit(solver, path, u):
    F = Family(solver.load, solver.R.T @ solver.axis)
    Y = regressor(solver.body, *path)[:, :, solver.Z] @ solver.T
    lo, hi = F.intervals(Y)
    assert np.all(hi >= lo - 1e-10)
    rad = (hi - lo) * 0.5
    mid = (hi + lo) * 0.5
    i, j = np.unravel_index(np.argmax(rad), rad.shape)
    C = F.coefficients(Y[i, j])
    _, left = F.maximize(-C, True)
    _, right = F.maximize(C, True)
    H = np.stack([left, right])
    identity = float(np.max(abs(solver.X @ (H - solver.load).T)))
    errors = (H - solver.load) @ Y[i, j]
    np.testing.assert_allclose(errors, [lo[i, j], hi[i, j]], atol=2e-9)
    return {
        "worst": float(max(np.max(hi), np.max(-lo))),
        "radius": float(rad[i, j]),
        "tick": int(i),
        "port": int(j),
        "unseen": identity,
        "lower": left,
        "upper": right,
        "corrections": errors,
        "mid_peak": float(np.max(abs(u + mid))),
        "profile": np.max(rad, axis=1)[::20],
    }, u + mid
