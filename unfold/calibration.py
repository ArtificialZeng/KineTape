"""Separate analytical check with access to matched ideal mechanical responses."""

import numpy as np


def normal_energy(g, d, second, v, rank=5):
    """Second-order energy left after cancelling every first-order cross term."""
    e, U = np.linalg.eigh(g)
    if e[-rank] <= 0.0:
        raise ValueError("invalid rank")
    w = d @ v
    return float(0.5 * v @ second @ v - np.sum((U[:, -rank:].T @ w) ** 2 / e[-rank:]))


def mass(g, d, second, h, k, u):
    """Recover mass in the same scale as the two load fields at a simple rank loss."""
    from .witness import signal

    S, V, c, _ = signal(g, d, h, k)
    if V.shape[1] != 1:
        raise ValueError("expected one null vector")
    energy = normal_energy(g, d @ u, second, V[:, 0])
    if energy <= 0.0:
        raise ValueError("unresolved energy")
    return float(h @ c + (S[0] @ u) ** 2 / energy)
