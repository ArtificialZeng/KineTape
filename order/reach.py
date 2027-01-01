"""Conditional numerical reach exclusion using two short products and a linear enclosure."""

import numpy as np
from scipy.spatial.transform import Rotation


def half(W, P, c, h, ix):
    n, m = c.shape
    x = np.zeros((n, 3))
    Q = np.tile(np.eye(3), (n, 1, 1))
    X = np.zeros((n, 6, m))
    theta = pos = distance = 0.0
    for i in ix:
        p = P[i]
        w = W[i]
        rate = np.linalg.norm(w)
        alpha = theta
        theta = theta + h[:, i] * rate
        a = np.linalg.norm(p)
        span = abs(c[:, i]) + h[:, i]
        distance = distance + a * span
        pos = pos + 0.5 * a * (
            alpha**2 * span + 2 * alpha * h[:, i] + rate * h[:, i] ** 2
        )
        b = Q @ w
        X[:, :3, i] = Q @ p - np.cross(b, x)
        X[:, 3:, i] = b
        q = c[:, i, None]
        u = q * w
        t = np.linalg.norm(u, axis=1, keepdims=True)
        r = 0.5 * np.sinc(t / (2 * np.pi)) ** 2
        l = np.where(
            t < 1.0e-4,
            1.0 / 6.0 - t * t / 120.0,
            (1.0 - np.sinc(t / np.pi)) / np.maximum(t**2, 1.0e-18),
        )
        z = np.cross(u, p)
        step = q * (p + r * z + l * np.cross(u, z))
        x += np.einsum("nij,nj->ni", Q, step)
        Q = Q @ Rotation.from_rotvec(u).as_matrix()
    X[:, :3] += np.cross(X[:, 3:].transpose(0, 2, 1), x[:, None]).transpose(0, 2, 1)
    return x, Q, X, pos, 0.5 * theta**2, distance


def contract(W, P, goal, U, c, h):
    _n, m = c.shape
    k = m // 2
    x, Q, F, dp, da, _ = half(W, P, c, h, range(k))
    y, R, G, ep, ea, d = half(W, P, -c, h, range(m - 1, k - 1, -1))
    y = goal + y @ U.T
    R = U @ R
    G[:, :3] = U @ G[:, :3]
    G[:, 3:] = U @ G[:, 3:]
    # F's left velocity and G's right velocity each enter with positive sign
    # because the right product is evaluated with negated coordinates.
    Z = R @ Q.transpose(0, 2, 1)
    Y = 0.5 * (Z - Z.transpose(0, 2, 1))
    r = np.column_stack([x - y, Y[:, [1, 2, 0], [2, 0, 1]]])
    J = F.copy()
    J[:, :3] += G[:, :3]
    J[:, 3:] += (
        0.5 * (np.trace(Z, axis1=1, axis2=2)[:, None, None] * np.eye(3) - Z) @ G[:, 3:]
    )
    p = 0.001 + dp + ep + np.deg2rad(0.5) * d
    w = np.deg2rad(0.5) + da + ea
    A = np.linalg.pinv(J, rcond=1.0e-10)
    B = A @ J
    center = c - np.einsum("nij,nj->ni", A, r)
    radius = (
        np.linalg.norm(A[:, :, :3], axis=2) * p[:, None]
        + np.linalg.norm(A[:, :, 3:], axis=2) * w[:, None]
        + np.einsum("nij,nj->ni", abs(B - np.eye(m)), h)
    )
    radius = radius * 1.00000001 + 1.0e-9
    lo = np.maximum(c - h, center - radius)
    hi = np.minimum(c + h, center + radius)
    ok = np.all(hi >= lo, axis=1) & np.all(
        abs(r)
        <= np.einsum("nij,nj->ni", abs(J), h)
        + np.column_stack([p, p, p, w, w, w])
        + 1.0e-9,
        axis=1,
    )
    return ((lo + hi) * 0.5)[ok], ((hi - lo) * 0.5)[ok]


def search(W, P, goal, U, cap=4096):
    c = np.zeros((1, len(W)))
    h = np.ones_like(c) * 0.5
    counts = []
    for it in range(45):
        n = len(c)
        c, h = contract(W, P, goal, U, c, h)
        counts.append([n, len(c)])
        if len(c) == 0:
            return counts
        if len(c) > cap:
            return counts
        dim = np.argmax(
            h * (np.linalg.norm(W, axis=1) + 2 * np.linalg.norm(P, axis=1)), axis=1
        )
        rows = np.arange(len(c))
        h[rows, dim] *= 0.5
        z = np.zeros_like(c)
        z[rows, dim] = h[rows, dim]
        c = np.vstack([c - z, c + z])
        h = np.vstack([h, h])
    return counts
