"""Angular gain envelope from samples of a column of the motor inertia.

Separate diagnostic. It never enters the frozen transport experiment.
"""

from math import asin, sqrt

import numpy as np


def coefficients(samples, screw):
    """Return the polynomial in delta = 2 - 2 cos(angle per sample)."""
    n = 6 if screw else 4
    y = np.asarray(samples, dtype=float).reshape(len(samples), -1)
    if len(y) != n or not np.isfinite(y).all():
        raise ValueError(f"expected {n} finite vectors")
    d = np.diff(y, axis=0)
    if screw:
        return np.stack(
            [np.diff(d, n=4, axis=0)[0], 2 * (d[1] - 2 * d[2] + d[3]), d[2]]
        )
    return np.stack([d[0] - 2 * d[1] + d[2], d[1], np.zeros_like(d[1])])


def envelope(samples, step, eps, screw=False, depth=22):
    """Cover possible gain magnitudes with a hull. 0 < gain*step <= pi/2.

    Exclude an entire interval only when its center residual exceeds both
    its possible change and the largest noise allowance within that interval.
    Numerical enclosure in double precision, not interval arithmetic.
    """
    if not (
        step > 0 and eps >= 0 and np.isfinite([step, eps]).all() and 1 <= depth <= 45
    ):
        raise ValueError("bad step, tolerance or resolution")
    a, b, c = coefficients(samples, screw)
    order = 2 if screw else 1
    pad = 128 * np.finfo(float).eps * np.linalg.norm(samples)

    def edge(first):
        stack = [(0.0, 2.0, 0)]
        while stack:
            lo, hi, k = stack.pop()
            h = (lo + hi) * 0.5
            t = (hi - lo) * 0.5
            f = np.linalg.norm(a + h * (b + h * c))
            radius = t * (np.linalg.norm(b + 2 * h * c) + t * np.linalg.norm(c))
            if f > radius + 2 * eps * (4 - lo) ** order + pad:
                continue
            if k == depth or f + radius <= 2 * eps * (4 - hi) ** order:
                u = lo if first else hi
                return 2 * asin(0.5 * sqrt(u)) / step
            left, right = (lo, h, k + 1), (h, hi, k + 1)
            stack.extend([right, left] if first else [left, right])
        return None

    lo = edge(True)
    return None if lo is None else (lo, edge(False))


def turn(hull, target, tolerance):
    """Smallest worst-case angular error on a positive gain interval."""
    if hull is None:
        return None
    lo, hi = hull
    if not 0 <= lo <= hi or hi == 0 or tolerance < 0:
        raise ValueError("bad gain interval or tolerance")
    q = 2 * target / (lo + hi)
    worst = abs(target) * (hi - lo) / (lo + hi)
    return q, worst, bool(worst <= tolerance)
