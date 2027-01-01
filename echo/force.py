"""Payload inverse dynamics in a chart scaled by the square root of mass."""

import numpy as np
from scipy.spatial.transform import Rotation

from plumb.algebra import Frame

TRI = np.triu_indices(3)


def pack(f):
    root = np.sqrt(f.mass)
    return np.r_[f.P.ravel() * root, f.W.ravel(), f.I[TRI], root * f.up]


def split(x, n):
    p, w = (
        x[..., : 3 * n].reshape(*x.shape[:-1], n, 3),
        x[..., 3 * n : 6 * n].reshape(*x.shape[:-1], n, 3),
    )
    I = np.zeros((*x.shape[:-1], 3, 3))
    I[..., TRI[0], TRI[1]] = I[..., TRI[1], TRI[0]] = x[..., -9:-3]
    return p, w, I, x[..., -3:]


def frame(x, o):
    p, w, I, z = split(x, len(o))
    root = np.linalg.norm(z)
    return Frame(w, p / root, z / root, I, root**2, o, 3, 3, None, None)


def wrench(x, pos, vel, acc):
    """Transport spatial velocities and accelerations, then pull the wrench back."""
    t, n = pos.shape
    p, w, I, z = split(x, n)
    a = pos[:, :, None] * w
    angle = np.linalg.norm(a, axis=2)
    rot = Rotation.from_rotvec(a.reshape(-1, 3)).as_matrix().reshape(t, n, 3, 3)
    b = 0.5 * np.sinc(angle / (2 * np.pi)) ** 2
    c = np.where(
        angle < 1e-4,
        1 / 6 - angle**2 / 120,
        (1 - np.sinc(angle / np.pi)) / np.maximum(angle**2, 1e-20),
    )
    cross = np.cross
    d = cross(a, p)
    shift = pos[:, :, None] * (p + b[:, :, None] * d + c[:, :, None] * cross(a, d))
    V, W, A, B = np.zeros((4, t, 3))
    A[:] = 9.81 * z

    def action(i, y):
        return np.einsum("tij,ti->tj", rot[:, i], y)

    for i in range(n):
        r = shift[:, i]
        u = vel[:, i, None]
        v = acc[:, i, None]
        V = action(i, V + cross(W, r)) + u * p[i]
        W = action(i, W) + u * w[i]
        A = (
            action(i, A + cross(B, r))
            + v * p[i]
            - u * (cross(w[i], V) + cross(p[i], W))
        )
        B = action(i, B) + v * w[i] - u * cross(w[i], W)
    F = A + cross(W, V)
    N = B @ I + cross(W, W @ I)
    y = np.empty_like(pos)
    for i in reversed(range(n)):
        y[:, i] = F @ p[i] + N @ w[i]
        F = np.einsum("tij,tj->ti", rot[:, i], F)
        N = np.einsum("tij,tj->ti", rot[:, i], N) + cross(shift[:, i], F)
    return y


def jets(X, n):
    """Batch of local wrench coefficients, ordered as 1, q, a, a*q, v*v."""
    p, w, I, z = split(X, n)
    i, k = np.triu_indices(n, 1)
    a, b = np.triu_indices(n)
    h = p @ z[:, :, None]
    G = p @ p.transpose(0, 2, 1) + (w @ I) @ w.transpose(0, 2, 1)
    K = np.zeros_like(G)
    K[:, a, b] = K[:, b, a] = np.einsum("tij,tj->ti", np.cross(w[:, a], p[:, b]), z)
    g = np.cross(w[:, i], p[:, k]) - np.cross(w[:, k], p[:, i])
    spin = np.cross(w[:, i], w[:, k])
    C = g @ p.transpose(0, 2, 1) + (spin @ I) @ w.transpose(0, 2, 1)
    D = np.zeros((len(X), n, n, n))
    D[:, i, :, k] = C.swapaxes(0, 1)
    D += D.swapaxes(1, 2).copy()
    gamma = 0.5 * (D + D.transpose(0, 1, 3, 2) - D.transpose(0, 3, 1, 2))
    vv = gamma[:, :, a, b] * np.where(a == b, 1.0, 2.0)
    return np.concatenate(
        (9.81 * h, 9.81 * K, G, D.reshape(len(X), n, n * n), vv), axis=2
    ).transpose(0, 2, 1)
