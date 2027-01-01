"""The zero reduced-energy point of the affine serial-chain family (theory audit)."""

import itertools

import numpy as np

from pivot.geometry import motion
from weave.identify import skew


def zero_point(model):
    parent = model[0]
    n = len(parent)
    if len(np.unique(parent)) != n:
        raise ValueError("A serial chain is required")
    _, ell, order = motion(model, np.zeros((1, n)), np.eye(3))
    origin = np.zeros_like(ell)
    for i, j in itertools.pairwise(order):
        origin[j] = origin[i] + ell[i]
    left = skew(origin)
    right = skew(origin + ell)
    J = left @ left - right @ right
    i, j = np.triu_indices(3)
    packed = J[:, i, j] * np.where(i == j, 1.0, 2.0)
    return np.r_[packed.ravel(), origin[:-1].ravel(), 1.0, np.zeros(9)]


def rescale(model, z, drive, factor):
    if factor <= 0 or z[-10] != 1:
        raise ValueError("Positive factor and empty unit normalization required")
    anchor = zero_point(model)
    d = drive.copy()
    d[:, :3] *= factor
    return anchor + factor * (z - anchor), d
