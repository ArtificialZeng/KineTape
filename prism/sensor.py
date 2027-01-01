"""Evaluator-side rendering from integrated world trajectories."""

import numpy as np

from catfall.motion import HZ
from spindle.policy import ancestry


def sample(m, start, stop, j):
    rng = np.random.default_rng(m.seed + 32117 + 10000000 * (j + 1))
    phase = np.exp(1j * rng.uniform(-np.pi, np.pi))
    c = complex(*rng.uniform(-0.075, 0.075, 2))
    bias = 0.30 * complex(*rng.normal(size=2))
    x = np.vstack([a[2] for a in m.record])[start:stop]
    cargo = np.concatenate([a[3] for a in m.record])[start:stop]
    path = ancestry(m.parent)[j] if j >= 0 else np.zeros(m.n)
    R = np.exp(1j * x[:, 0])
    y = cargo + R * (c - m.p + x[:, 1:] @ (path * m.v))
    z = phase * R[1:-1].conj() * np.diff(y, n=2) * HZ**2 + bias
    z += m.acc_sd * (rng.normal(size=len(z)) + 1j * rng.normal(size=len(z)))
    return z


def transmit(z, w, cuts):
    from cove.identify import LIMIT

    clipped = np.clip(z.real, -LIMIT, LIMIT) + 1j * np.clip(z.imag, -LIMIT, LIMIT)
    return int(np.searchsorted(cuts, abs(np.vdot(w, clipped))))
