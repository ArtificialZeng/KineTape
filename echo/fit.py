"""Fit the load's motion law directly to the residual of the two passes."""

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares

from .force import frame, jets, pack, wrench


def design(q, v, a):
    i, j = np.triu_indices(q.shape[1])
    return np.column_stack(
        [
            np.ones(len(q)),
            q,
            a,
            (a[:, :, None] * q[:, None, :]).reshape(len(q), -1),
            v[:, i] * v[:, j],
        ]
    )


def refine(f, record, steps=4, width=2.0, fix=True):
    q, v, a, y = record
    n = q.shape[-1]
    X = design(q, v, a)

    def smooth(Y):
        return gaussian_filter1d(Y, width, axis=0)

    Q, R = np.linalg.qr(smooth(X), mode="reduced")
    x0 = pack(f)
    weight = np.r_[
        np.full(3 * n, 0.026), np.full(3 * n, 0.002), np.full(6, 0.5), np.full(3, 0.01)
    ]
    sliding = np.linalg.norm(f.W, axis=1) < 0.20
    if fix:
        weight[3 * n : 6 * n][np.repeat(sliding, 3)] = 100.0
        x0[3 * n : 6 * n][np.repeat(sliding, 3)] = 0.0
    x = x0.copy()
    delta = np.diag(1.0e-6 * np.maximum(1.0, abs(x)))
    for _ in range(steps):
        cur = jets(x[None], n)[0]
        target = R @ cur + Q.T @ smooth(y - wrench(x, q, v, a))

        def cost(z, target=target):
            return np.r_[(R @ jets(z[None], n)[0] - target).ravel(), weight * (z - x0)]

        def grad(z):
            L = jets(np.vstack((z, z + delta)), n)
            return np.vstack(
                [
                    ((R @ (L[1:] - L[:1])).reshape(len(z), -1).T / delta.diagonal()),
                    np.diag(weight),
                ]
            )

        sol = least_squares(cost, x, jac=grad, method="lm", max_nfev=15, ftol=1e-7)
        x = sol.x
    err = smooth(y - wrench(x, q, v, a))
    return frame(x, f.order), float(np.sqrt(np.mean(err**2))), sol


def incremental(record):
    from tare.coeff import fit

    q, v, _a, y = record
    D = np.stack((q, v, y), axis=1)
    return fit(D)
