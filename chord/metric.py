"""Reconstruct the kinetic energy after eliminating free translation."""

import numpy as np

from pivot.geometry import motion
from weave.identify import matvec, skew


def tensor(packed):
    # Pivot uses symmetrized unit entries as symmetric basis matrices.
    A = np.zeros((*packed.shape[:-1], 3, 3))
    A[(Ellipsis,) + np.triu_indices(3)] = packed
    return (A + A.swapaxes(-1, -2)) * 0.5


def transport(model, z, q):
    """Total normalized angular momentum for unit base and joint rates."""
    P, _c, _h, w = model
    n = len(P)
    theta = z[-10]
    I = tensor(z[: 6 * (n + 1)].reshape(-1, 6) / theta)
    o = z[6 * (n + 1) : -10].reshape(-1, 3) / theta
    Q, ell, order = motion(model, q, np.broadcast_to(np.eye(3), (len(q), 3, 3)))
    X = matvec(Q, ell)
    U = np.zeros((len(q), n + 1, 3, 3 + n))
    U[:, -1, :, :3] = np.eye(3)
    ancestor = np.zeros((n, n), bool)
    offsets = matvec(Q[:, P] - Q[:, :-1], o)
    anchors = np.zeros_like(X)
    for j in order[1:]:
        i = P[j]
        U[:, j] = U[:, i]
        U[:, j, :, j + 3] = Q[:, i] @ w[j]
        anchors[:, j] = anchors[:, i] + offsets[:, j]
        if i != -1:
            ancestor[:, j] = ancestor[:, i]
        ancestor[j, j] = True
    lines = anchors[:, :-1] + matvec(Q[:, :-1], o)
    V = -skew(X) @ U
    for j in order[:0:-1]:
        X[:, P[j]] += X[:, j]
        V[:, P[j]] += V[:, j]
    D, u = X[:, -1], V[:, -1]
    v = skew(matvec(Q[:, :-1], o)) @ U[:, :-1] - skew(matvec(Q[:, P], o)) @ U[:, P]
    spin = Q @ I @ Q.swapaxes(-1, -2) @ U
    H = (
        spin.sum(1)
        + (skew(offsets) @ V[:, :-1] + skew(X[:, :-1]) @ v).sum(1)
        - skew(D) @ u
    )
    return H, D, u, lines, U, ancestor, anchors, Q


def inertia(model, z, q, cargo=None):
    H, D, u, lines, U, ancestor, anchors, Q = transport(model, z, q)
    n = len(model[0])
    M = np.zeros((len(q), 3 + n, 3 + n))
    M[:, :3] = H
    M[:, 3:, :3] = H[:, :, 3:].transpose(0, 2, 1)
    a = U[:, np.arange(n), :, 3 + np.arange(n)].transpose(1, 0, 2)
    j = u[:, :, 3:]
    d = D[:, None] - lines
    F = a @ H[:, :, 3:] + np.cross(a, d) @ j
    F = F * ancestor
    M[:, 3:, 3:] = F + F.transpose(0, 2, 1) * (~ancestor) - j.transpose(0, 2, 1) @ j
    if cargo is None:
        return M
    holder, p, s = cargo
    l = anchors[:, holder] + matvec(Q[:, holder], p + s)
    B = l - D
    L = skew(lines - l[:, None]) @ a[..., None]
    J = np.zeros((len(q), 3, n + 6))
    J[:, :, :3] = -skew(B)
    J[:, :, 3 : 3 + n] = (L[..., 0] * ancestor[:, holder, None]).transpose(0, 2, 1) - j
    J[:, :, 3 + n :] = Q[:, holder]
    theta = z[-10]
    I = Q[:, holder] @ tensor(z[-6:] / theta) @ Q[:, holder].transpose(0, 2, 1)
    T = U[:, holder]
    M += T.transpose(0, 2, 1) @ I @ T
    M = np.pad(M, ((0, 0), (0, 3), (0, 3))) + theta * J.transpose(0, 2, 1) @ J
    return M, B, J
