"""Intersect planar strips with one or more unreliable gauges."""

import numpy as np


def vertices(A, b, eps, faults=1, span=0.18):
    """All feasible pair crossings, including vertices of lower-dimensional pieces.

    The support square is trusted. A ball covers the whole solution iff
    it covers these crossings. Never take a convex hull before rejecting rows.
    """
    A, b, eps = map(np.asarray, (A, b, eps))
    n = len(A)
    if (
        A.shape != (n, 2)
        or b.shape != (n,)
        or eps.shape != (n,)
        or np.any(eps < 0)
        or not 0 <= faults <= n
    ):
        raise ValueError("invalid strips")
    if not np.isfinite(np.c_[A, b, eps]).all() or not 0 < span < np.inf:
        raise ValueError("invalid inputs")
    h = np.vstack([A, A, np.eye(2), np.eye(2)])
    d = np.r_[b + eps, b - eps, span, span, -span, -span]
    i, j = np.triu_indices(len(h), 1)
    det = h[i, 0] * h[j, 1] - h[j, 0] * h[i, 1]
    keep = abs(det) > 1e-14
    i, j = i[keep], j[keep]
    points = (
        (d[i, None] * h[j] - d[j, None] * h[i])[:, ::-1] * [1, -1] / det[keep, None]
    )
    valid = np.all(abs(points) <= span + 1e-11, axis=1)
    valid &= np.sum(abs(points @ A.T - b) > eps + 1e-10, axis=1) <= faults
    return points[valid]


def enclosing(points):
    """Incremental minimum enclosing disk in two dimensions."""
    if not len(points):
        return None, np.inf
    center, r2 = points[0], 0.0
    for i, x in enumerate(points):
        if (x - center) @ (x - center) <= r2 + 1e-16:
            continue
        center, r2 = x, 0.0
        for j, y in enumerate(points[:i]):
            if (y - center) @ (y - center) <= r2 + 1e-16:
                continue
            center = (x + y) * 0.5
            r2 = (x - center) @ (x - center)
            for z in points[:j]:
                if (z - center) @ (z - center) <= r2 + 1e-16:
                    continue
                h = np.array([y - x, z - x])
                center = x + np.linalg.solve(h, (h * h).sum(1) / 2)
                r2 = (x - center) @ (x - center)
    return center, float(np.linalg.norm(points - center, axis=1).max())
