"""A small least-squares projection onto physical, rigid-load models."""

import numpy as np
from scipy.optimize import least_squares


def basis(A):
    q, r = np.linalg.qr(A)
    return q * np.where(np.diag(r) < 0, -1.0, 1.0)


def project(X, D, c, T, F, K=None):
    # The vertical translation is already fixed. Choose two other translations.
    z = c / np.linalg.norm(c)
    L = np.linalg.svd(F - np.outer(z, z @ F), full_matrices=False)[0]
    U = np.column_stack([L[:, :2], z])
    V = np.linalg.qr(U, mode="complete")[0][:, 3:]
    # ad on translations is a skew matrix. Extract the axial vector.
    if T is None:
        Y = np.eye(3) * 15.0
    else:
        S = np.einsum("ni,ijk,ja,kb->nba", V.T, T, U, U)
        S = 0.5 * (S - S.transpose(0, 2, 1))
        Y = S[:, [2, 0, 1], [1, 2, 0]]
    i, k = np.triu_indices(len(X), 1)
    u, v = np.triu_indices(len(X))
    mass = c @ c

    def unpack(x):
        Z = np.column_stack([x[:6].reshape(3, 2), np.zeros(3)])
        A = basis(U + V @ Z)
        B = basis(V - U @ Z.T)
        return X @ A, X @ B, x[6:].reshape(3, 3)

    def res(x):
        p, t, y = unpack(x)
        w = t @ y
        a = np.cross(w[i], p[k]) - np.cross(w[k], p[i])
        b = np.cross(w[i], w[k]) @ np.linalg.inv(y)
        d = np.zeros_like(D)
        d[i, :, k] = a @ p.T + b @ t.T
        e = (d + d.swapaxes(0, 1) - D).ravel()
        if K is None:
            return e
        # Hessian of gravitational potential divided by g.
        pred = np.sqrt(mass) * np.cross(w[u], p[v])[:, 2]
        return np.r_[e, 0.12 * (pred - K[u, v])]

    x = np.r_[np.zeros(6), Y.ravel()]
    if abs(np.linalg.det(Y)) < 1.0e-6:
        raise ValueError("angular chart singular")
    x = least_squares(res, x, method="lm", max_nfev=45, ftol=1.0e-9).x
    p, t, y = unpack(x)
    yi = np.linalg.inv(y)
    return t @ y, p / np.sqrt(mass), np.array([0.0, 0.0, 1.0]), yi @ yi.T
