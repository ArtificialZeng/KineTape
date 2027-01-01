"""Let the first singular factor move through zero in a signed chart."""

import numpy as np
from scipy.optimize import least_squares

from keel.fit import Evidence
from plumb.algebra import Frame
from plumb.refine import basis
from tare.recover import Sensitivity

from .witness import local


def adjust(case, initial, weight=80.0):
    """Initialize from the rank-five fit and refine one otherwise discarded coordinate."""
    g, d, h, k = local(case.A, case.B, case.o)
    ev, V = np.linalg.eigh(g)
    o = case.o
    if len(o) != 6:
        raise ValueError("requires six carrier axes")
    X = np.column_stack((np.zeros(len(o)), V[:, -5:] * np.sqrt(ev[-5:])))
    F = np.eye(6)[:, 3:]
    axis = np.linalg.lstsq(X, h, rcond=None)[0]
    axis /= np.linalg.norm(axis)
    axes = np.linalg.svd(F - np.outer(axis, axis @ F), full_matrices=False)[0]
    F = np.column_stack([axes[:, :2], axis])
    R = np.linalg.qr(F, mode="complete")[0][:, 3:]
    i, j = np.triu_indices(len(o), 1)
    a, b = np.triu_indices(len(o))

    def parts(x):
        A = x[:9].reshape(3, 3)
        y = x[9:18].reshape(3, 3)
        Z = X.copy()
        Z[:, 0] = V[:, 0] * x[18]
        p = Z @ basis(F + R @ A)
        t = Z @ basis(R - F @ A.T)
        return p, t, t @ y, np.linalg.inv(y)

    def residual(x):
        p, t, w, inv = parts(x)
        linear = np.cross(w[i], p[j]) - np.cross(w[j], p[i])
        spin = np.cross(w[i], w[j]) @ inv
        D = np.zeros_like(d)
        D[i, :, j] = linear @ p.T + spin @ t.T
        curv = np.cross(w[a], p[b]) @ x[-3:]
        moments = np.linalg.eigvalsh(inv @ inv.T)
        triangle = max(0.0, moments[-1] - 0.98 * (moments[0] + moments[1]))
        floor = max(0.0, 0.0001 - moments[0])
        return np.r_[
            (D + D.swapaxes(0, 1) - d).ravel(),
            4.0 * (p @ x[-3:] - h),
            0.22 * (curv - k[a, b]),
            weight * (x[18] ** 2 - ev[0]),
            4.0 * triangle,
            4.0 * floor,
        ]

    def decode(x):
        p, _t, w, inv = parts(x)
        size = np.linalg.norm(x[-3:])
        return Frame(
            w, p / size, x[-3:] / size, inv @ inv.T, size**2, o, 3, 3, None, ev
        )

    start = initial.model.r.sol.x
    x = np.insert(start, 18, 0.0)
    sol = least_squares(residual, x, method="lm", max_nfev=35, ftol=1e-8)
    r = Sensitivity(sol, decode, d, k, h)
    return Evidence(case.B, decode(sol.x), r).solve()
