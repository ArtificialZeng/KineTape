from itertools import product

import numpy as np


def certify(y, floor, neighbors, anchors, weights, loads):
    """Return (x_lo, x_hi), (r_lo, r_hi), and contact labels.

    Supply NumPy vectors and (lower, upper) array pairs. Neighbor indices
    and weights have shape (N, degree); pad with valid indices and zero weights.
    """
    amin, amax = anchors
    wmin, wmax = weights
    fmin, fmax = loads
    if not (
        np.all(amin > 0)
        and np.all(amin <= amax)
        and np.all(wmin >= 0)
        and np.all(wmin <= wmax)
        and np.all(fmin <= fmax)
    ):
        raise ValueError(
            "Require ordered intervals, positive anchors and nonnegative weights"
        )

    y = np.maximum(y, floor)
    delta = y[neighbors] - y[:, None]
    num_lo = fmin + (np.where(delta >= 0, wmin, wmax) * delta).sum(axis=1)
    num_hi = fmax + (np.where(delta >= 0, wmax, wmin) * delta).sum(axis=1)
    b_lo = np.minimum(num_lo / amin, num_lo / amax) - y
    b_hi = np.maximum(num_hi / amin, num_hi / amax) - y
    lower = np.maximum(floor, y - np.minimum(y - floor, -b_lo).max(initial=0))
    upper = y + b_hi.max(initial=0)

    near_lo, near_hi = lower[neighbors], upper[neighbors]
    xmin, xmax = upper, lower
    for corner in product((False, True), repeat=neighbors.shape[1]):
        edge = np.where(corner, wmax, wmin)
        degree = edge.sum(axis=1)
        low = fmin + (edge * near_lo).sum(axis=1)
        high = fmax + (edge * near_hi).sum(axis=1)
        xmin = np.minimum(xmin, low / (degree + np.where(low >= 0, amax, amin)))
        xmax = np.maximum(xmax, high / (degree + np.where(high >= 0, amin, amax)))
    xmin = np.maximum(floor, xmin)

    gap_lo = floor[:, None] - xmax[neighbors]
    gap_hi = floor[:, None] - xmin[neighbors]
    smin = np.minimum(amin * floor, amax * floor) - fmax
    smax = np.maximum(amin * floor, amax * floor) - fmin
    smin = smin + (np.where(gap_lo >= 0, wmin, wmax) * gap_lo).sum(axis=1)
    smax = smax + (np.where(gap_hi >= 0, wmax, wmin) * gap_hi).sum(axis=1)
    status = np.select(
        [smin > 0, smin == 0, smax < 0],
        ["loaded", "contact", "free"],
        default="uncertain",
    )
    return (xmin, xmax), (np.maximum(smin, 0), np.maximum(smax, 0)), status
