"""Local coupling during one short section of the reach."""

import numpy as np
from scipy.ndimage import gaussian_filter1d

from plumb.policy import smooth
from tare.proprio import proxy

from .fit import Station


def reach(last, q, duration=400, window=320):
    t = smooth(np.arange(duration + window) / (duration - 1.0))
    cmd = last + t[:, None] * (q - last)
    rng = np.random.default_rng(6119)
    ripples = gaussian_filter1d(rng.normal(size=(window, len(q))), 2.0, axis=0)
    u = np.arange(window)
    cmd[duration:] += 0.003 * ripples * smooth(np.minimum(u, u[::-1]) / 22)[:, None]
    return cmd


def measure(log, ref, k, B, model, window=320):
    data = proxy(log[-window:], ref[-window:], k)
    q, v, y = data[:-1].transpose(1, 0, 2)
    center = q.mean(axis=0)
    a = np.diff(data[:, 1], axis=0) * 1000.0
    D = B.derivative
    gamma = D + D.transpose(0, 2, 1) - D.transpose(2, 0, 1)
    y = (
        y
        - np.einsum("ijk,tj,tk->ti", D, a, q - center)
        - 0.5 * np.einsum("ijk,tj,tk->ti", gamma, v, v)
        - (q - center) @ B.stiffness.T
    )
    X = np.column_stack((np.ones(len(v)), v, a))
    X = gaussian_filter1d(X, 1.35, axis=0)
    y = gaussian_filter1d(y, 1.35, axis=0)
    n = len(k)
    w = np.linalg.lstsq(X, y, rcond=None)[0]
    L = w[-n:]
    A = 0.5 * (L + L.T) - B.mass
    o = model.o
    other = center.copy()
    other[o] = 0.0
    A -= D @ other
    a0 = A[np.ix_(o, o)][model.tri]
    spread = np.linalg.inv(X.T @ X).diagonal()[-n:] ** 0.5
    e = np.mean((y - X @ w) ** 2, axis=0) ** 0.5
    noise = np.outer(spread, e)
    noise = np.hypot(noise, noise.T)[np.ix_(o, o)][model.tri]
    std = np.hypot(0.035, noise / model.noise)
    return Station(center[o], a0, std)
