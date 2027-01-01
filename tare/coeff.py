"""Local motor coefficients with a rigid-body correction for velocity forces."""

import numpy as np
from scipy.ndimage import gaussian_filter1d

from plumb.infer import Jet

from .sense import features


def fit(data, width=1.65):
    X, y = features(data)
    _q, v, _ = data[:-1].transpose(1, 0, 2)
    n = len(v.T)
    i, j = np.triu_indices(n)
    m = 1 + 3 * n + n * n
    X = gaussian_filter1d(X, width, axis=0)
    y = gaussian_filter1d(y, width, axis=0)
    scale = np.linalg.norm(X, axis=0)
    Q, R = np.linalg.qr(X / scale, mode="reduced")
    Y = Q.T @ y
    coef = np.linalg.solve(R, Y) / scale[:, None]

    def derivative(coef):
        D = coef[3 * n + 1 : m].T.reshape(n, n, n)
        return 0.5 * (D + D.swapaxes(0, 1))

    d = derivative(coef)
    gamma = d + d.transpose(0, 2, 1) - d.transpose(2, 0, 1)
    penalty = gamma[:, i, j].T * np.where(i == j, 0.5, 1.0)[:, None]
    w = (
        np.linalg.solve(R[:m, :m], Y[:m] - R[:m, m:] @ (penalty * scale[m:, None]))
        / scale[:m, None]
    )
    K = w[1 : n + 1].T
    M = w[2 * n + 1 : 3 * n + 1]
    return Jet(
        w[0],
        0.5 * (K + K.T),
        0.5 * (M + M.T),
        derivative(w),
        np.mean((y - X @ coef) ** 2, axis=0) ** 0.5,
    )
