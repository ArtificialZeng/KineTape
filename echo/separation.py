"""Exact finite-record contrast for one unknown Lipschitz output channel."""

import numpy as np
from scipy.spatial.distance import cdist


def distance(states, contrast, L, eps=0.0):
    """Return set distance in the sup norm, a closest pair and a critical sample pair.

    states contains one row per sample, scaled into the desired Euclidean metric.
    contrast is prediction A minus B at each sample, zero on the free record.
    The returned nuisance values are sampled from two L-Lipschitz functions.
    """
    states, contrast = np.asarray(states, float), np.asarray(contrast, float)
    if states.ndim != 2 or len(states) == 0 or contrast.shape != (len(states),):
        raise ValueError("one contrast per state required")
    if not (
        np.isfinite(states).all()
        and np.isfinite(contrast).all()
        and 0 <= L < np.inf
        and 0 <= eps < np.inf
    ):
        raise ValueError("invalid observations or bounds")
    cost = 2 * L * cdist(states, states)
    gap = contrast[:, None] - contrast[None, :] - cost
    i, j = np.unravel_index(gap.argmax(), gap.shape)
    radius = gap[i, j] / 2
    h = np.max(contrast[:, None] - radius - cost, axis=0)
    return max(0.0, float(radius - 2 * eps)), (-h / 2, h / 2), (int(i), int(j))
