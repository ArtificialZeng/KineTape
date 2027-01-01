"""Estimate the noise floor before testing the rank of any locked port."""

import numpy as np
from scipy.optimize import least_squares

from .infer import cross, estimate, matrix


def noise_model(X0, y0, b):
    v = y0 - X0 @ b
    sigma = np.sqrt(np.sum(v * v) / ((len(v) - 13) * v.shape[1]))
    L = np.array([matrix(t).ravel() for t in np.eye(13)]).T @ np.linalg.pinv(X0)
    return sigma, np.linalg.cholesky(L @ L.T) * max(sigma, 1.0e-11)


def classify(G, C):
    """Distance to each lower-rank model in units of reconstructed noise."""
    u, s, v = np.linalg.svd(G, full_matrices=False)

    def fit(k):
        x = np.sqrt(s[:k])
        guess = np.r_[(u[:, :k] * x).ravel(), (x[:, None] * v[:k]).ravel()]
        scale = np.linalg.inv(C)

        def residual(a):
            return (
                scale
                @ (a[: 4 * k].reshape(4, k) @ a[4 * k :].reshape(k, 3) - G).ravel()
            )

        f = least_squares(residual, guess, max_nfev=45, ftol=1.0e-7)
        return 2 * f.cost

    a = fit(1)
    if a < 33.0:
        return 1, [a, None]
    b = fit(2)
    return (2 if b < 24 else 3), [a, b]


def fields(t):
    return np.column_stack((cross(t[3:]), t[:3]))


def antisymmetric(M):
    return (M - M.T)[[2, 0, 1], [1, 2, 0]]


def project(raw, precision, g, C, kind):
    """Impose symmetry of JG softly with propagated moment errors."""
    if kind == 1:
        return np.r_[
            np.linalg.solve(precision[:3, :3], (precision @ raw)[:3]), np.zeros(3)
        ]
    S = np.diag([1.0, 1.0, 1.0, 10.0])
    A = np.array([antisymmetric(fields(t) @ S @ g) for t in np.eye(6)]).T
    E = np.array([antisymmetric(fields(raw) @ S @ col.reshape(4, 3)) for col in C.T]).T
    weight = A.T @ np.linalg.solve(E @ E.T + 1.0e-24 * np.eye(3), A)
    return np.linalg.solve(precision + 0.4 * weight, precision @ raw)


def adapt(X0, y0, b, X, z):
    model = estimate(b, X, z)
    sigma, C = noise_model(X0, y0, b)
    G = [matrix(c) for c in b[:, 6:].T]
    costs = []
    for j, g in enumerate(G):
        model.kind[j], cost = classify(g, C)
        costs.append(cost)
    # Inverse of I + X(X0'X0)^-1 X' via Woodbury.
    delta = z - X @ b
    W = delta[:, :6]
    Y = W - X @ np.linalg.solve(X0.T @ X0 + X.T @ X, X.T @ W)
    H = Y.T @ W
    U = np.linalg.solve(H, Y.T @ delta[:, 6:]).T
    for j in model.active:
        raw = U[j]
        P = H / (sigma**2 * (1 + raw @ raw) + 1.0e-24)
        t = project(raw, P, G[j], C, model.kind[j])
        model.V[j], model.W[j] = t[:3], t[3:]
    model.l = b[:3, 6:].T + model.mass * (model.V + np.cross(model.W, model.lever))
    return model, sigma, costs
