"""Inspect the multiplication law from a metric and its first derivative."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .jacobi import solve
from .refine import project


def extract(X, T):
    # Killing form in the orthonormal energy chart.
    K = np.einsum("ijk,lkj->il", T, T)
    eig, P = np.linalg.eigh(K)
    F = P[:, -3:]
    angular = np.einsum("ni,ijk,ja,kb->nba", X, T, F, F)
    S = 0.5 * (angular - angular.transpose(0, 2, 1))
    W = S[:, [2, 0, 1], [1, 2, 0]]
    return W, F, eig


@dataclass
class Frame:
    W: np.ndarray
    P: np.ndarray
    up: np.ndarray
    I: np.ndarray
    mass: float
    order: np.ndarray
    linear: int
    rank: int
    ratio: float
    eigen: np.ndarray


def decode(G, D, h, order, K=None, controls=False):
    order = np.asarray(order, dtype=int)
    g = G[np.ix_(order, order)]
    d = D[np.ix_(order, order, order)]
    vals, V = np.linalg.eigh(g)
    if len(vals) < 6 or vals[-6] <= 1.0e-5:
        raise ValueError("unresolved sixth direction")
    X = V[:, -6:] * np.sqrt(vals[-6:])
    c = np.linalg.lstsq(X, h[order], rcond=None)[0]
    mass = c @ c
    T, rank, add, ratio = solve(X, d)
    W, F, eig = extract(X, T)
    P = X @ F / np.sqrt(mass)
    up = F.T @ c
    up /= np.linalg.norm(up)
    R = np.linalg.pinv(W)
    I = R @ (g - mass * P @ P.T) @ R.T

    def package(W, P, up, I):
        return Frame(W, P, up, I, mass, order, rank, rank + add, ratio, eig)

    raw = package(W, P, up, I)
    curv = None if K is None else K[np.ix_(order, order)]
    result = package(*project(X, d, c, T, F, curv))
    if controls:
        try:
            cold = cold_start(X, d, c, curv, package)
        except (ValueError, np.linalg.LinAlgError, FloatingPointError):
            cold = None
        return result, raw, cold
    return result


def cold_start(X, d, c, curv, package):
    """Same optimization with a top-variance translation plane and no bracket."""
    return package(*project(X, d, c, None, np.eye(6)[:, -3:], curv))


def moving(frame, q):
    w = frame.W
    step = w * q[:, None]
    R = Rotation.from_rotvec(step).as_matrix()
    theta = np.linalg.norm(step, axis=1)
    b = 0.5 * np.sinc(0.5 * theta / np.pi) ** 2
    c = np.where(
        theta < 1.0e-4,
        1 / 6 - theta**2 / 120,
        (1 - np.sinc(theta / np.pi)) / np.maximum(theta**2, 1.0e-18),
    )
    z = np.cross(step, frame.P)
    delta = q[:, None] * (frame.P + b[:, None] * z + c[:, None] * np.cross(step, z))
    p, Q = np.zeros(3), np.eye(3)
    for L, U in zip(delta, R, strict=True):
        p += Q @ L
        Q = Q @ U
    return p, Q


def predicted(frame, q, start, height):
    p0, U0 = moving(frame, start[frame.order])
    p, U = moving(frame, q[frame.order])
    return p - p0 - frame.up * height, Rotation.from_matrix(U @ U0.T).as_rotvec()


def inverse(frame, height, initial, start):
    p0, U0 = moving(frame, start[frame.order])
    target = p0 + frame.up * height

    def residual(q):
        p, U = moving(frame, q)
        return np.r_[
            p - target,
            0.13 * Rotation.from_matrix(U @ U0.T).as_rotvec(),
            0.0005 * (q - initial),
        ]

    out = start.copy()
    out[frame.order] = least_squares(
        residual,
        np.clip(initial, -0.48, 0.48),
        bounds=(-0.5, 0.5),
        max_nfev=36,
        gtol=1.0e-10,
    ).x
    return out
