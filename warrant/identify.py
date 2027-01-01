"""From locked readings to outer bounds for every possible working screw."""

from dataclasses import dataclass

import numpy as np

from screw.infer import Model, cross, matrix

from .load import BASIS, load
from .slabs import Unresolved, enclose


@dataclass
class Body:
    model: Model
    p: np.ndarray
    dp: np.ndarray
    dw: np.ndarray
    dl: np.ndarray
    db: np.ndarray
    dr: float
    dm: float
    theta: np.ndarray
    raw: np.ndarray
    radius: np.ndarray


def inverse_box(A, E, b, e):
    """|A-A_true|<=E and |b-b_true|<=e, componentwise. Rows of b are RHSs."""
    inv = np.linalg.inv(A)
    M = abs(inv) @ E
    if np.linalg.norm(M, np.inf) >= 0.85:
        raise Unresolved("conditioning")
    center = b @ inv.T
    r = (e + abs(center) @ E.T) @ abs(inv).T
    radius = np.linalg.solve(np.eye(len(A)) - M, r.T).T
    return center, radius * 1.000001 + 1.0e-10


def bound(X0, y, X, z, cap, archive=None, source=None):
    """No simulator access. The inverse is a choice of six test directions only."""
    full = np.eye(13)
    theta, delta, r, dr = load(X0, y, X, z, cap, archive, source)
    m, dm = theta[0], delta[0]
    U = np.eye(6)
    U[:3, 3:] = cross(r)
    mapping = np.einsum("ijk,jl->ilk", BASIS, U)
    H = (mapping @ theta)[:12]
    cov = (np.linalg.inv(X0.T @ X0) + np.linalg.inv(X.T @ X))[:12, :12]
    left = np.linalg.solve(cov, H).T
    D = np.linalg.solve(left @ H, left) @ full[:12]
    n = y.shape[1] - 6
    dirs = np.vstack((D, full[:3]))
    readings = []
    for j in range(6, 6 + n):
        before = enclose(
            X0, y[:, j], cap, np.vstack((dirs, full[3:12])), archive, source
        )
        cols = np.vstack((dirs, full[-1]))
        after = enclose(X, z[:, j], cap, cols, archive, source)
        readings.append((before, after))
    ext = np.array(
        [
            post[:, :9] - pre[:, :9] * np.array([1.0, -1.0])[:, None]
            for pre, post in readings
        ]
    )
    A = D[:, :12] @ H
    E = abs(np.einsum("ij,jkl->ikl", D, mapping)) @ delta
    raw, radius = inverse_box(A, E, ext[:, 0, :6], ext[:, 1, :6])
    W = raw[:, 3:].copy()
    P = raw[:, :3].copy()
    dw = np.linalg.norm(radius[:, 3:], axis=1)
    dp = np.linalg.norm(radius[:, :3], axis=1) + (np.linalg.norm(W, axis=1) + dw) * dr
    # Bounds from the drive specification. No axis count or order supplied.
    w = np.linalg.norm(W, axis=1)
    p = np.linalg.norm(P, axis=1)
    for j in range(n):
        if w[j] + dw[j] < 0.65:
            W[j] = 0.0
            dw[j] = 0.0
            P[j] = raw[j, :3]
            dp[j] = np.linalg.norm(radius[j, :3])
    inactive = (w + np.linalg.norm(radius[:, 3:], axis=1) < 0.65) & (p + dp < 0.05)
    active = (w > np.linalg.norm(radius[:, 3:], axis=1)) | (
        np.linalg.norm(P, axis=1) > dp
    )
    if np.any(inactive == active) or not np.any(active):
        raise Unresolved("support")
    W[inactive] = P[inactive] = 0.0
    dw[inactive] = dp[inactive] = 0.0
    V = P - np.cross(W, r)
    # Only adjacent drives certified to be sliders may commute in the order test.
    lift = np.array([matrix(row).ravel() for row in full[:12]])
    sing = np.linalg.svd(
        np.array([matrix(row[0, 6:]) for row, _ in readings]), compute_uv=False
    )
    floor = np.array([np.linalg.norm(row[1, 6:] @ abs(lift)) for row, _ in readings])
    kind = (sing > floor[:, None]).sum(axis=1)
    for j in np.flatnonzero(active):
        pitch = W[j] @ V[j] / max(W[j] @ W[j], 1.0e-16)
        kind[j] = 1 if dw[j] == 0.0 else (2 if abs(pitch) < 0.0175 else 3)
    g = np.array([a[:, 6:] for _, a in readings])
    model = Model(
        kind, sing, m, r, W, V, np.flatnonzero(active), g[:, 0, :3], g[:, 0, 3]
    )
    return Body(
        model,
        P,
        dp,
        dw,
        np.linalg.norm(g[:, 1, :3], axis=1),
        g[:, 1, 3],
        dr,
        dm,
        theta,
        raw,
        radius,
    )
