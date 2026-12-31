"""Sharp horizontal transfer with unknown yaw and constant sensor offset.

Vectors in the plane are complex numbers. Distances use a common unit.
This reduced experiment has exact local displacements, unlike the arm estimator.
"""

from dataclasses import dataclass
from itertools import combinations

import numpy as np


@dataclass(frozen=True)
class Disk:
    center: complex
    radius: float
    support: tuple
    weights: tuple


def enclosing(positions):
    """Smallest enclosing disk by its two or three supporting samples."""
    x = np.asarray(positions, dtype=complex)
    if x.ndim != 1 or not len(x) or not np.isfinite(x).all():
        raise ValueError("need finite planar samples")
    diameter = abs(x[:, None] - x)
    i, j = np.unravel_index(np.argmax(diameter), diameter.shape)
    scale = diameter[i, j]
    if scale == 0:
        return Disk(complex(x[0]), 0.0, (0,), (1.0,))
    z = (x - x[0]) / scale
    c = (z[i] + z[j]) / 2

    def answer(center, radius, idx, w):
        return Disk(
            complex(x[0] + scale * center),
            float(scale * radius),
            tuple(map(int, idx)),
            tuple(map(float, w)),
        )

    if max(abs(z - c)) <= 0.5 + 1.0e-12:
        return answer(c, 0.5, (i, j), (0.5, 0.5))
    # A non-diametric optimum has three active constraints. Any feasible
    # circumcenter in their convex hull certifies global optimality.
    from scipy.spatial import ConvexHull

    corners = ConvexHull(np.column_stack([z.real, z.imag])).vertices
    for a, b, c in combinations(corners, 3):
        v = z[[b, c]] - z[a]
        M = np.column_stack([v.real, v.imag])
        if abs(np.linalg.det(M)) < 1.0e-14:
            continue
        v0 = np.linalg.solve(M, abs(v) ** 2 / 2)
        u, t = np.linalg.solve(M.T, v0)
        if min(u, t, 1 - u - t) < -1.0e-12:
            continue
        center = z[a] + complex(*v0)
        radius = abs(center - z[a])
        if max(abs(z - center)) <= radius + 1.0e-12:
            return answer(center, radius, (a, b, c), (1 - u - t, u, t))
    raise ArithmeticError("ill-conditioned support")


def risk(length, radius, epsilon):
    if min(length, radius, epsilon) < 0:
        raise ValueError("negative distance")
    return length * (1 if radius == 0 else min(1.0, epsilon / radius))


def minimum_path(height, length, tolerance, epsilon, *, bias=True):
    """Vertical task. Positive noise and nonzero tolerance in a single length unit."""
    if min(height, length) < 0 or min(epsilon, tolerance) <= 0:
        raise ValueError("invalid budget")
    if tolerance >= length:
        return float(height)
    return float(np.hypot(height, (4 if bias else 2) * epsilon * length / tolerance))


def inverse(gain, uncertainty, target, floor=1.0):
    """Robust inverse even when the horizontal scale is unknown above floor."""
    if (
        uncertainty < 0
        or floor <= 0
        or not np.isfinite([gain, uncertainty, target, floor]).all()
    ):
        raise ValueError("invalid parameters")
    if uncertainty >= floor:
        return 0j
    den = abs(gain) ** 2 + uncertainty**2
    if den == 0:
        raise ValueError("zero gain contradicts floor")
    raw = target * complex(gain).conjugate() / den
    return raw / max(1.0, abs(raw) * floor / abs(target)) if target else 0j


def command(local, measured, target, epsilon, floor=1.0):
    """Minimax for the observation design, without estimating the sensor offset."""
    x, y = np.asarray(local, complex), np.asarray(measured, complex)
    if x.shape != y.shape or not np.isfinite(y).all():
        raise ValueError("incompatible measurements")
    d = enclosing(x)
    L = abs(target)
    if floor <= 0:
        raise ValueError("nonpositive gain floor")
    bound = risk(L, d.radius * floor, epsilon)
    if d.radius * floor <= epsilon:
        return 0j, bound, d
    idx = list(d.support)
    # Subtract an arbitrary measured origin to improve numerical conditioning.
    gain = (
        sum(d.weights * (np.conj(x[idx] - d.center) * (y[idx] - y[idx[0]])))
        / d.radius**2
    )
    return inverse(gain, epsilon / d.radius, target, floor), bound, d


def twins(local, epsilon):
    """One shared observation and two rotations and offsets realizing it."""
    x = np.asarray(local, complex)
    d = enclosing(x)
    s = risk(1, d.radius, epsilon)
    a = np.sqrt(max(0.0, 1 - s * s))
    return a * x, [(a + 1j * w, -1j * w * d.center) for w in (s, -s)]


def first_guaranteed(points, observations, epsilon, tolerance, target):
    """First design-guaranteed answer from a causal stream, using no future pose."""
    if min(tolerance, epsilon) < 0:
        raise ValueError("negative tolerance")
    x = []
    y = []
    for a, b in zip(points, observations, strict=True):
        x.append(a)
        y.append(b)
        u, bound, d = command(x, y, target, epsilon)
        if bound <= tolerance:
            return len(x), u, bound, d
    return None
