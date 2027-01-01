"""Local differential lift. Receives a motor log and a scalar target."""

import numpy as np

from .tree import infer, related


def plan(A, B, height, qstart):
    G = B.mass - A.mass
    active = np.diag(G) > 0.00012
    parent, adj, chains = infer(A, B, active)
    relation = related(parent)
    i = np.flatnonzero(active)
    D = B.derivative - A.derivative
    # An ancestor cannot change the common kinetic energy of two descendants.
    mask = relation.copy()
    np.fill_diagonal(mask, False)
    clean = D * (mask[:, None, :] | mask[None, :, :])
    clean *= active[:, None, None] * active[None, :, None] * active[None, None, :]
    G = G + clean @ qstart
    h = (B.static - A.static + (B.stiffness - A.stiffness) @ qstart) / 9.81
    eig, V = np.linalg.eigh(G[np.ix_(i, i)])
    ids = np.flatnonzero(eig > 1.0e-5)[-6:]
    inv = np.zeros_like(G)
    inv[np.ix_(i, i)] = (V[:, ids] / eig[ids]) @ V[:, ids].T
    c = inv @ h
    first = c * height

    def correction(d):
        v = (d @ first) @ first - 0.5 * np.einsum("ijk,i,j->k", d, first, first)
        return -0.5 * inv @ v

    change = correction(clean)
    return {
        "active": i,
        "parent": parent,
        "adj": adj,
        "chains": chains,
        "mass": c @ h,
        "spectrum": eig,
        "rank": len(ids),
        "first": first,
        "bend": change,
        "raw": correction(D),
        "straight": height * h / (max(np.linalg.norm(h), 1.0e-10) * 0.17),
    }
