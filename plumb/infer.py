"""Joint space observations only."""

from dataclasses import dataclass

import numpy as np


def code(n, ticks=2100, amp=0.004):
    """All drives move concurrently, with smooth endpoints."""
    rng = np.random.default_rng(8291)
    t = np.arange(ticks) * 0.001
    phi = rng.uniform(-np.pi, np.pi, (n, 19))
    freq = rng.uniform(3.0, 28.0, (n, 19))
    x = np.sin(2 * np.pi * t[:, None, None] * freq + phi).sum(axis=2) * np.sqrt(2 / 19)
    from scipy.ndimage import gaussian_filter1d

    x = 0.78 * x + 1.25 * gaussian_filter1d(rng.normal(size=x.shape), 1.6, axis=0)
    u = np.minimum(1.0, np.minimum(t, t[-1] - t) / 0.18)
    return x * amp * (u**3 * (10 - 15 * u + 6 * u**2))[:, None]


@dataclass
class Jet:
    static: np.ndarray
    stiffness: np.ndarray
    mass: np.ndarray
    derivative: np.ndarray
    rms: np.ndarray


def fit(data, dt=0.001, width=0.0):
    q, v, u = data[:-1].transpose(1, 0, 2)
    a = np.diff(data[:, 1], axis=0) / dt
    n = q.shape[1]
    i, j = np.triu_indices(n)
    # Local rigid dynamics. Use separate coefficients for the quadratic velocity nuisance.
    X = np.column_stack(
        [
            np.ones(len(q)),
            q,
            v,
            a,
            (a[:, :, None] * q[:, None, :]).reshape(len(q), -1),
            v[:, i] * v[:, j],
        ]
    )
    if width:
        from scipy.ndimage import gaussian_filter1d

        # Average the complete equation, preserving products of simultaneous signals.
        X = gaussian_filter1d(X, width, axis=0)
        u = gaussian_filter1d(u, width, axis=0)
    scale = np.linalg.norm(X, axis=0)
    Q, R = np.linalg.qr(X / scale, mode="reduced")
    coef = np.linalg.solve(R, Q.T @ u) / scale[:, None]
    K = coef[1 : n + 1].T
    M = coef[2 * n + 1 : 3 * n + 1]
    dM = coef[3 * n + 1 : 3 * n + 1 + n * n].T.reshape(n, n, n)
    return Jet(
        coef[0],
        0.5 * (K + K.T),
        0.5 * (M + M.T),
        0.5 * (dM + dM.swapaxes(0, 1)),
        np.mean((u - X @ coef) ** 2, axis=0) ** 0.5,
    )
