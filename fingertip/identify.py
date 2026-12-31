"""Infer a hinge chain from a stream of single XYZ positions and scrambled ports."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from stranger.sense import Body, Frame, Limits


def skew(v):
    return np.cross(np.asarray(v)[..., None, :], np.eye(3)).swapaxes(-1, -2)


def jet(q, p):
    """Local quadratic initializer. Its coefficients are refined on the full motion."""
    n = q.shape[1]
    i, j = np.triu_indices(n)
    design = np.column_stack([np.ones(len(q)), q, q[:, i] * q[:, j] / (1.0 + (i == j))])
    if len(q) < design.shape[1]:
        raise ValueError("too few views")
    beta, _, rank, _ = np.linalg.lstsq(design, p, rcond=1e-8)
    if rank != design.shape[1]:
        raise ValueError("insufficient variation")
    h = np.empty((n, n, 3))
    h[i, j] = h[j, i] = beta[n + 1 :]
    return beta[0], beta[1 : n + 1], h


def ranked(jac, hessian, count=8):
    """Profile the angular generator for each possible downstream subset."""
    n = len(jac)
    norm = np.linalg.norm(jac, axis=1)
    if norm.min() < 1.0e-7:
        raise ValueError("no visible motion for a port")
    basis = np.linalg.svd((jac / norm[:, None])[:, None, :])[2][:, 1:].transpose(
        0, 2, 1
    )
    cross = -skew(jac)
    cache = {0: [(0.0, (), ())]}
    for mask in range(1, 1 << n):
        choices = []
        ports = [j for j in range(n) if (mask >> j) & 1]
        for i in ports:
            # Cross partials involving later ports constrain this same axis.
            design = cross[ports].reshape(-1, 3) @ basis[i]
            y = hessian[i, ports].ravel()
            z = np.linalg.lstsq(design, y, rcond=None)[0]
            gain = np.linalg.norm(z)
            z *= np.clip(gain, 0.60, 1.4) / max(1.0e-9, gain)
            cost = np.sum((design @ z - y) ** 2)
            w = basis[i] @ z
            for old, order, axes in cache[mask ^ (1 << i)]:
                choices.append((old + cost, (i, *order), (w, *axes)))
        cache[mask] = sorted(choices, key=lambda x: x[0])[:count]
    return cache[(1 << n) - 1]


def blocks(x, q):
    """Position and Jacobian for a product of rotations about unknown lines."""
    n = q.shape[1]
    w = x[3 : 3 + 3 * n].reshape(n, 3)
    c = x[3 + 3 * n :].reshape(n, 3)
    a = q[:, :, None] * w
    r = Rotation.from_rotvec(a.reshape(-1, 3)).as_matrix().reshape(len(q), n, 3, 3)
    t = np.linalg.norm(a, axis=-1)[:, :, None, None]
    k = skew(a)
    sinc = np.sinc(t / np.pi)
    left = (
        np.eye(3)
        + 0.5 * np.sinc(t / (2 * np.pi)) ** 2 * k
        + ((1 - sinc) / np.maximum(t * t, 1e-14)) * (k @ k)
    )
    p = x[:3]
    rel = np.empty_like(a)
    for i in reversed(range(n)):
        rel[:, i] = (r[:, i] @ (p - c[i])[..., None])[..., 0]
        p = rel[:, i] + c[i]
    out = np.empty((len(q), 3, len(x)))
    dw = -skew(rel) @ left * q[:, :, None, None]
    rot = np.broadcast_to(np.eye(3), (len(q), 3, 3))
    for i in range(n):
        out[:, :, 3 + 3 * i : 6 + 3 * i] = rot @ dw[:, i]
        out[:, :, 3 + 3 * n + 3 * i : 6 + 3 * n + 3 * i] = rot @ (np.eye(3) - r[:, i])
        rot = rot @ r[:, i]
    out[:, :, :3] = rot
    # Gauge: for each axis use the point closest to the world origin.
    g = np.sum(w * c, axis=1)
    dg = np.zeros((n, len(x)))
    j = np.arange(n)[:, None]
    ix = 3 + 3 * j + np.arange(3)
    dg[j, ix] = c
    dg[j, ix + 3 * n] = w
    return p, out, g, dg


def fit(q, points, order, w, c, home):
    n = len(order)
    qm = q[:, order]

    def fun(x):
        p, j, g, dg = blocks(x, qm)
        fun.jac = np.vstack([j.reshape(-1, len(x)), dg])
        return np.r_[(p - points).ravel(), g]

    x0 = np.r_[home, w.ravel(), c.ravel()]
    sol = least_squares(
        fun, x0, jac=lambda x: fun.jac, method="lm", max_nfev=36, ftol=1.0e-9
    )
    p = sol.x[:3]
    w, c = sol.x[3:].reshape(2, n, 3)
    frame = Frame(
        np.zeros(n),
        np.tile(np.eye(3), (n + 1, 1, 1)),
        np.vstack([np.zeros((n, 3)), p]),
        None,
    )
    edges = [
        (i, i + 1, k, "R", a, -np.cross(a, b), 0.0, 0.0)
        for i, (k, a, b) in enumerate(zip(order, w, c))
    ]
    err = np.linalg.norm(sol.fun[:-n].reshape(-1, 3), axis=1)
    return (
        Body(frame, edges, Limits(rho=0.0, alpha=0.0)),
        float(np.mean(err**2) ** 0.5),
        float(err.max()),
    )


def discover(q, points, count=8):
    home, j, h = jet(q, points)
    trials = []
    for rank, (_, order, axes) in enumerate(ranked(j, h, count)):
        w = np.array(axes)
        v = j[list(order)] - np.cross(w, home)
        c = np.cross(w, v) / np.maximum(1e-8, np.sum(w * w, axis=1)[:, None])
        b, rms, worst = fit(q, points, order, w, c, home)
        trials.append((b, rms, worst, rank + 1))
    return sorted(trials, key=lambda row: row[1])
