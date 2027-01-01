"""Synthesize a forward transit between two stops with a choice of smooth detours."""

import numpy as np
from scipy.spatial.transform import Rotation

from screw.infer import regressors

from .load import BASIS


def candidate(start, end, duration, n, code):
    """Independent orientation and transverse displacement. All derivatives vanish at rest."""
    s = np.linspace(0.0, 1.0, n)[:, None]
    b = 10 * s**3 - 15 * s**4 + 6 * s**5
    db = 30 * s**2 * (1 - s) ** 2
    ddb = 60 * s * (1 - s) * (1 - 2 * s)
    direction = end - start
    p = start + direction * b
    v = direction * db
    a = direction * ddb
    identity = np.tile(np.eye(3), (n, 1, 1))
    if code < 0:
        return (
            identity,
            p,
            v / duration,
            a / duration**2,
            np.zeros_like(v),
            np.zeros_like(a),
        )
    rng = np.random.default_rng(1327 + code)
    # A flat window over most of the transit, joined to zero with quintics.
    u = np.minimum(s, 1 - s) * 5.0
    t = np.minimum(u, 1.0)
    window = t**3 * (10 - 15 * t + 6 * t**2)
    dw = np.sign(0.5 - s) * 150 * t**2 * (1 - t) ** 2
    ddw = 1500 * t * (1 - t) * (1 - 2 * t)
    freq = 2 * np.pi * rng.uniform(1.35, 3.0, (1, 6)) * duration
    phase = freq * s + rng.uniform(0.0, 2 * np.pi, (1, 6))
    amplitude = rng.uniform(0.78, 1.0, (1, 6)) * np.r_[[0.022] * 3, [0.197] * 3]
    sin, cos = np.sin(phase) * amplitude, np.cos(phase) * amplitude
    h = window * sin
    dh = dw * sin + window * freq * cos
    ddh = (ddw - window * freq**2) * sin + 2 * dw * freq * cos
    d = direction / np.linalg.norm(direction)
    P = np.eye(3) - np.outer(d, d)
    p += h[:, :3] @ P
    v += dh[:, :3] @ P
    a += ddh[:, :3] @ P
    R = identity
    w = np.zeros_like(a)
    alpha = np.zeros_like(a)
    for j, axis in enumerate(np.eye(3)):
        S = Rotation.from_rotvec(h[:, j + 3, None] * axis).as_matrix()
        R = R @ S
        z = dh[:, j + 3, None] * axis
        prev = np.einsum("tji,tj->ti", S, w)
        alpha = (
            np.einsum("tji,tj->ti", S, alpha)
            + np.cross(prev, z)
            + ddh[:, j + 3, None] * axis
        )
        w = prev + z
    return R, p, v / duration, a / duration**2, w / duration, alpha / duration**2


def arrange(start, end, duration, n, prior=None, theta=None):
    """Select a path with either broad empty excitation or a tighter predicted load fit."""
    best = None
    for k in range(18):
        c = candidate(start, end, duration, 121, k)
        X = regressors(*c)
        if np.linalg.matrix_rank(X) < 13:
            continue
        N = X.T @ X / len(X)
        if prior is not None:
            N += prior
        if theta is None:
            score = np.linalg.slogdet(N)[1]
        else:
            J = BASIS @ theta
            score = -np.trace(np.linalg.inv(J.T @ N @ J))
        if best is None or score > best[0]:
            best = score, k
    return best[1], candidate(start, end, duration, n, best[1])
