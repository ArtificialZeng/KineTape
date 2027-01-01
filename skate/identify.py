"""Use the inferred direction of center acceleration and a torque integral."""

import numpy as np
from scipy.integrate import cumulative_simpson

from pivot.geometry import eq, motion
from weave.identify import dd, matvec, record


def velocity(X):
    return (X[:-4] - 8 * X[1:-3] + 8 * X[3:-1] - X[4:]) / 0.024


def axis(model, pin, bias):
    q, R, d = record(pin, bias)
    Q, ell, _ = motion(model, q, R)
    D = matvec(Q, ell).sum(1)
    signals = dd(d + D)
    _, _s, V = np.linalg.svd(signals, full_matrices=False)
    n = V[0]
    mat = n @ dd(np.eye(3) - R)
    p = np.linalg.lstsq(mat, dd(d) @ n, rcond=None)[0]
    b = D - R @ p
    rate = velocity(b)
    U = (rate @ n)[:, None] * n
    area = cumulative_simpson(np.cross(rate, U), dx=0.002, axis=0, initial=0)
    correction = area - np.cross(b[2:-2], U)
    return p, n, correction, R[-1].T @ n


def solve(model, free, pin, bias):
    p, _n, h, normal = axis(model, pin, bias)
    A, O, b, _ = eq(model, pin, False)
    H = h[: len(b) // 3 * 10].reshape(-1, 10, 3).mean(1)
    rhs = b + H.reshape(-1, 1)

    # Eliminate the unknown initial angular momentum of this segment.
    def demean(x):
        L = x.reshape(len(H), 3, -1)
        return (L - L.mean(0)).reshape(x.shape)

    f = eq(model, free, False)
    A, O, b = [
        np.vstack([first, demean(second)]) for first, second in zip(f, (A, O, rhs))
    ]
    C = np.column_stack([O, b])
    C -= A @ np.linalg.lstsq(A, C, rcond=1.0e-5)[0]
    O, b = C[:, :-1], C[:, -1]
    offset, _, rank, s = np.linalg.lstsq(O, b, rcond=1.0e-4)
    return (offset.reshape(-1, 3), p, np.std(b - O @ offset), rank, s), normal
