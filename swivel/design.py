"""Synthesize a loaded motion that distinguishes currently feasible transmissions."""

import numpy as np

LOW, HIGH = 0.65, 1.20
EPS = 0.016
GAP = 2 * EPS + 0.002
BUDGET = 0.025
CAP = 0.35


def common(turn):
    return min(CAP, EPS * (abs(turn) / BUDGET - 1) / ((LOW + HIGH) / 2))


def code(n, lo, hi, center):
    """Minimum squared displacement from a common target, up to permutation."""
    best = None
    for k in range(n + 1):
        # At optimum every adjacent gap is tight. There are k negative levels.
        m = np.where(np.arange(n) < k, hi, lo)
        M = np.where(np.arange(n) < k, lo, hi)
        scale = np.ones(n)
        offset = np.zeros(n)
        for i in range(n - 1):
            scale[i + 1] = M[i] * scale[i] / m[i + 1]
            offset[i + 1] = (M[i] * offset[i] + GAP) / m[i + 1]
        zeros = -offset / scale
        left, right = max(zeros[k:], default=-np.inf), min(zeros[:k], default=np.inf)
        x = np.clip(scale @ (center - offset) / (scale @ scale), left, right)
        z = x * scale + offset
        cost = float(np.sum((z - center) ** 2))
        if best is None or cost < best[0]:
            best = cost, z
    return best[1]


def posterior(n, history):
    """Union of signed gain intervals indexed by drive. Empty means conflict."""
    fits = []
    for j in range(n):
        for sign in (-1, 1):
            l, h = LOW, HIGH
            for x, y in history:
                a = x[j] * sign
                if abs(a) < 1.0e-12:
                    if abs(y) > EPS:
                        l, h = 1.0, 0.0
                    continue
                left, right = sorted(((y - EPS) / a, (y + EPS) / a))
                l, h = max(l, left), min(h, right)
            if l <= h:
                fits.append((j, sign, l, h))
    return fits


def next_motion(n, turn, history, mode):
    a = common(turn)
    if mode == "uniform":
        return np.linspace(-CAP, CAP, n)
    if mode == "fixed":
        return code(n, LOW, min(HIGH, LOW + 2 * EPS / a), a / 2)
    if mode != "active":
        raise ValueError(mode)
    fits = posterior(n, history)
    if len(fits) != n or len({f[1:] for f in fits}) != 1:
        raise ValueError("no common gain interval")
    _, sign, lo, hi = fits[0]
    target = 2 * sign * turn / (lo + hi)
    return code(n, lo, hi, (a + target / n) / 2)


def decision(n, turn, history):
    fits = posterior(n, history)
    if len(fits) != 1:
        raise ValueError("ambiguous drive" if fits else "inconsistent turn")
    index, sign, lo, hi = fits[0]
    d = np.zeros(n)
    d[index] = 2 * turn * sign / (lo + hi)
    radius = abs(turn) * (hi - lo) / (hi + lo)
    return d, index, (lo + hi) * sign / 2, radius
