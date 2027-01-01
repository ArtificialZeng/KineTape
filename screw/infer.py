"""Sensor-side identification. No simulator imports."""

from dataclasses import dataclass

import numpy as np


def cross(a):
    x, y, z = a
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


def regressors(R, position, velocity, acc, w, alpha):
    a = np.einsum("tji,tj->ti", R, acc + [0.0, 0.0, 9.81])
    return np.column_stack(
        [a, alpha, w * w, 2 * w * np.roll(w, -1, axis=1), np.ones(len(w))]
    )


def matrix(coeff):
    """Reconstruct the four-by-three moment matrix from 13 coefficients."""
    a, b, c, d, e, f = coeff[6:12]
    Q = np.array([[a, d, f], [d, b, e], [f, e, c]])
    B = Q - 0.5 * np.trace(Q) * np.eye(3) - 0.5 * cross(coeff[3:6])
    return np.vstack((B, 0.1 * coeff[:3]))


@dataclass
class Model:
    kind: np.ndarray
    singular: np.ndarray
    mass: float
    lever: np.ndarray
    W: np.ndarray
    V: np.ndarray
    active: np.ndarray
    l: np.ndarray
    bias: np.ndarray


def estimate(empty, X, y):
    """A six-dimensional load regression, independent of the number of ports."""
    delta = y - X @ empty
    wrench = delta[:, :6]
    A = delta[:, 6:]
    U = np.linalg.lstsq(wrench, A, rcond=None)[0].T
    V, W = U[:, :3], U[:, 3:]
    # Force on a mass m with first moment h.
    a, b, c, d, e, f = X[:, 6:12].T
    d, e, f = d / 2, e / 2, f / 2
    i, j, k = X[:, 3:6].T
    D = np.array(
        [[-b - c, d - k, f + j], [d + k, -a - c, e - i], [f - j, e + i, -a - b]]
    ).transpose(2, 0, 1)
    F = np.concatenate((X[:, :3, None], D), axis=2)
    mass, *h = np.linalg.lstsq(F.reshape(-1, 4), wrench[:, :3].ravel(), rcond=None)[0]
    lever = np.asarray(h) / mass
    sing = np.linalg.svd(
        np.array([matrix(row) for row in empty[:, 6:].T]), compute_uv=False
    )
    kind = (sing > 10e-6).sum(axis=1)
    active = np.flatnonzero(np.linalg.norm(A, axis=0) / np.sqrt(len(y)) > 0.002)
    W[kind == 1] = 0.0
    W[np.setdiff1d(np.arange(len(kind)), active)] = 0.0
    V[np.setdiff1d(np.arange(len(kind)), active)] = 0.0
    l = empty[:3, 6:].T + mass * (V + np.cross(W, lever))
    return Model(kind, sing, mass, lever, W, V, active, l, empty[-1, 6:])


def certainty(X0, X, delta):
    """First-order noise scale of the inferred twists, including uncertainty of the tare."""
    D = np.linalg.pinv(delta[:, :6])
    # 100 micro-units uniform in each sensor. Factor 1.7 covers wrench channels
    # for a screw with vector norm below 1.37. Express translations in 15 cm units.
    J = np.column_stack((D, D @ X @ np.linalg.pinv(X0)))
    err = J * np.array([1 / 0.15] * 3 + [1.0] * 3)[:, None]
    return np.linalg.norm(err) * 1.7 * 0.0001 / np.sqrt(3)


def gravity_only(empty, X, y):
    """Drop cargo torque/centripetal signatures at the motors after fitting slopes."""
    model = estimate(empty, X, y)
    p = np.linalg.lstsq(X, y - X @ empty, rcond=None)[0][:3, 6:].T / model.mass
    for j in model.active:
        coeff = empty[:, 6 + j]
        l = coeff[:3]
        G = matrix(coeff)
        K = G[:3] - np.outer(model.lever, l)
        A = np.trace(K) * np.eye(3) - K
        rhs = np.cross(p[j], l)
        if model.kind[j] == 1:
            w = np.zeros(3)
        elif model.kind[j] == 2:
            axis = np.linalg.svd(G)[2][-1]
            col = A @ axis
            w = axis * (col @ rhs) / (col @ col + 1.0e-20)
        else:
            w = np.linalg.lstsq(A, rhs, rcond=None)[0]
        model.W[j] = w
        model.V[j] = p[j] - np.cross(w, model.lever)
        model.l[j] = l + model.mass * p[j]
    return model
