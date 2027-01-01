"""A cone of possible responses to a monotone change of unknown duration."""

import numpy as np
from scipy.linalg import solve_banded
from scipy.optimize import nnls

from .spring import DT, dot
from .watch import inspect


def dictionary(axes, theta, gamma, k, ticks, stride=9):
    # Generate the whole dictionary by solving one banded system.
    n = len(axes)
    h = k * DT**2
    mu = gamma * DT / 2
    ab = np.zeros((3, n))
    ab[0, :2] = 1.0
    ab[0, 2:] = dot(axes[1:-1], axes[2:]) + mu
    ab[1, 1:-1] = h - 2
    ab[2, :-2] = dot(axes[1:-1], axes[:-2]) - mu
    rhs = np.zeros((n, len(ticks)))
    rhs[2:] = theta * h * np.clip(np.arange(1, n - 1)[:, None] - ticks + 0.5, 0.0, 1.0)
    z = solve_banded((2, 0), ab, rhs, check_finite=False)
    y = z[:, None, :] * axes[:, :, None]
    return (y[2 * stride :] + y[: -2 * stride] - 2 * y[stride:-stride]).reshape(
        -1, len(ticks)
    )


def recover(err, a, start, spring, theta):
    at, amount, _ = inspect(err, a, start, spring, theta)
    left = start - 85
    v = err[left:]
    ticks = np.arange(85, len(v) - 20, 3)
    scale = 1.0e6

    def data(stride):
        rate = scale * (9 / stride) ** 1.5
        A = dictionary(a[left:], theta, *spring[:2], ticks, stride) * rate
        d = rate * (v[2 * stride :] + v[: -2 * stride] - 2 * v[stride:-stride]).ravel()
        return A, d

    mats, Y = zip(*(data(lag) for lag in (9, 32, 74)))
    A = np.vstack(mats)
    d = np.concatenate(Y)
    # Retain a single jump when it already explains most of the residual.
    if abs(amount) > 0.0017:
        col = np.concatenate(
            [
                scale
                * (9 / i) ** 1.5
                * dictionary(
                    a[left:], theta, *spring[:2], np.array([at - left]), i
                ).ravel()
                for i in (9, 32, 74)
            ]
        )
        if np.linalg.norm(d - col * amount) < 0.52 * np.linalg.norm(d):
            return [(at, amount)]
    # Scalar penalty on total change. Both signs compete on the same data.
    A = np.vstack([A, np.full(len(ticks), 680.0)])
    d = np.r_[d, 0.0]
    candidates = []
    for direction in (1.0, -1.0):
        x, norm = nnls(A, d * direction)
        candidates.append((norm, x * direction))
    score, x = min(candidates, key=lambda v: v[0])
    if score > 0.88 * np.linalg.norm(d):
        return []
    return [(int(t + left), float(xi)) for t, xi in zip(ticks, x) if abs(xi) > 1.0e-8]
