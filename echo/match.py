"""From commanded position and two encoder channels to a load-only observation."""

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import gaussian_filter1d

from tare.encoder import inputs


def clean(a):
    u = a.copy()
    path = np.cumsum(a[:, 1] * 0.001, axis=0)
    u[:, 0] = path + gaussian_filter1d(a[:, 0] - path, 60.0, axis=0)
    return u


def fit(a, u):
    X, y = inputs(a, u)
    scale = np.linalg.norm(X, axis=0)
    Q, R = np.linalg.qr(X / scale, mode="reduced")
    return np.linalg.solve(R, Q.T @ y) / scale[:, None]


@dataclass
class Pair:
    a: np.ndarray
    u: np.ndarray
    b: np.ndarray
    v: np.ndarray
    A: np.ndarray


def pair(raw):
    u, v = raw["u"][:1770], raw["v"]
    a, b = clean(raw["a"][: len(u)]), clean(raw["b"])
    return Pair(a, u, b, v, fit(a, u))


def witness(data, polynomial=False):
    """Return the measured incremental command, correcting the free prediction locally."""
    b = data.b
    XA, yA = inputs(data.a, data.u)
    XB, yB = inputs(b, data.v)
    y = yB - yA - (XB - XA) @ data.A
    if polynomial:
        # A stronger passive control learns a flexible position force from the free record.
        def aug(X):
            pos = X[:, 1 : 1 + b.shape[-1]] / 0.02
            return np.column_stack([X] + [pos**k for k in range(2, 9)])

        UA, UB = aug(XA), aug(XB)
        C = np.linalg.lstsq(UA, yA, rcond=1.0e-10)[0]
        y = yB - yA - (UB - UA) @ C
    q, w = b[:-1].transpose(1, 0, 2)
    acc = np.diff(b[:, 1], axis=0) * 1000.0
    use = slice(184, -8)
    return q[use], w[use], acc[use], y[use]


def track(a, u, read):
    """Estimate the load law from the prefix, and add it to the rest of the same stroke."""
    t = len(u)
    n = u.shape[1]
    a = clean(a[:t])
    XA, yA = inputs(a, u)
    A = fit(a, u)
    obs = np.empty_like(a)
    cmd = u.copy()
    # Constant, gravity curvature, acceleration, acceleration-position and velocity products.
    ids = np.r_[0 : 1 + n, 1 + 2 * n : XA.shape[1]]
    standard = np.r_[
        1.0,
        np.full(n, 0.05),
        np.full(n, 0.02),
        np.full(n * n, 0.015),
        np.full(n * (n + 1) // 2, 0.012),
    ]
    gram = np.eye(len(ids)) * 0.0003
    value = np.zeros((len(ids), n))
    for start in range(0, t, 24):
        stop = min(t, start + 24)
        if start >= 48:
            coeff = standard[:, None] * np.linalg.solve(gram, value)
            s = slice(start, min(stop, t - 1))
            cmd[s] += np.clip(XA[s][:, ids] @ coeff, -0.035, 0.035)
        obs[start:stop] = read(cmd[start:stop])
        lo = max(0, start - 1)
        Xb, yb = inputs(obs[lo:stop], cmd[lo:stop])
        prev = slice(lo, stop - 1)
        yy = yb - yA[prev] - (Xb - XA[prev]) @ A
        X = Xb[:, ids] * standard
        gram += X.T @ X
        value += X.T @ yy
    return obs, cmd
