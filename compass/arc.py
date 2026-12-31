"""Ideal, static, normalized projections. No arm dynamics or training."""

from math import acos, asin, cos, inf, pi, sin, sqrt


def optimum(theta, noise=1.0):
    """Infimum worst-case miss for a fixed accessible arc, radians."""
    if not (0 <= theta <= pi and noise > 0):
        raise ValueError("invalid width or error")
    if theta == 0:
        return inf
    a = 1 / sin(theta / 2)
    return noise * (a if theta <= pi / 2 else 1 / sqrt(1 - a * a / 4))


def minimum_arc(tolerance, noise=1.0):
    """Arc infimum, with infinity below the full-sweep floor."""
    if noise <= 0 or tolerance <= 0:
        raise ValueError("need positive scales")
    t = tolerance / noise
    if t < 2 / sqrt(3):
        return inf
    if t >= sqrt(2):
        return 2 * asin(1 / t)
    return 2 * asin(min(1, 1 / (2 * sqrt(1 - 1 / t**2))))


def schedule(faults):
    """The minimum-size nonadaptive schedule at 120 degrees."""
    if type(faults) is not int or faults < 0:
        raise ValueError("fault count")
    gamma = acos(1 / sqrt(3))
    return tuple(
        t
        for t in (pi / 6, gamma, pi / 2, pi - gamma, 5 * pi / 6)
        for _ in range(2 * faults + 1)
    )


def estimate(values, faults, noise=1.0):
    """Median per heading, then the center of all remaining solutions."""
    import numpy as np

    from .disk import enclosing, vertices

    angles = schedule(faults)
    if len(values) != len(angles) or not noise > 0:
        raise ValueError("wrong count or scale")
    A = np.array([(cos(t), sin(t)) for t in schedule(0)])
    b = np.median(np.asarray(values).reshape(5, -1), axis=1)
    # Center and normalize using the endpoints. All survivors in this frame
    # satisfy |x| <= 2/sqrt(3), |y| <= 2 by adding and subtracting those tests.
    origin = np.linalg.solve(A[[0, -1]], b[[0, -1]])
    v = vertices(A, (b - A @ origin) / noise, np.ones(5), faults=0, span=2.1)
    c, r = enclosing(v)
    if c is None:
        raise ValueError("incompatible intervals")
    return origin + c * noise, r * noise
