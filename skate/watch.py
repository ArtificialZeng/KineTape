"""Predict the inertial record conditional on measured joint and attitude motion."""

import numpy as np
from scipy.linalg import solve_banded

from .spring import DT, design, dot


def forecast(model, geo, raw, bias, body, spring, omega, events):
    _, theta, path, p, u, *_ = body
    gamma, k, at, shift, _ = spring
    G, S, Y = design(model, geo, raw, bias, path)
    a = S @ u
    x = np.r_[theta, p * theta]
    g = G @ x
    b = a[1:-1]
    n = len(g)
    T = np.arange(1, n - 1)
    mu = gamma * DT / 2
    h = k * DT**2
    ab = np.zeros((3, n))
    ab[0, :2] = 1.0
    ab[0, 2:] = dot(b, a[2:]) + mu
    ab[1, 1:-1] = h - 2
    ab[2, :-2] = dot(b, a[:-2]) - mu
    push = sum(
        amt * np.clip(T - index + 0.5, 0.0, 1.0)
        for index, amt in [(at, shift), *events]
    )
    y = np.r_[
        0.0,
        -a[0] @ (g[1] - g[0] - DT * np.cross(omega, theta * (p - model[1]))),
        h * theta * push - dot(b, np.diff(g, n=2, axis=0)),
    ]
    z = solve_banded((2, 0), ab, y, check_finite=False)
    return Y - g - z[:, None] * a, a, z / theta


def step_kernel(gamma, k):
    # Discrete impulse in the rest-coordinate derivative, ignoring
    # rotation only in the short matched filter.
    T = np.arange(140)
    mu = gamma * DT / 2
    h = k * DT**2
    z = np.zeros(len(T))
    for j in range(14, len(T) - 1):
        z[j + 1] = (
            (2 - h) * z[j] + (mu - 1) * z[j - 1] + h * (0.5 if j == 14 else 1.0)
        ) / (1 + mu)
    return z


def inspect(innovation, a, start, spring, theta):
    stride = 7
    gamma, k = spring[:2]

    def second(x):
        return x[2 * stride :] + x[: -2 * stride] - 2 * x[stride:-stride]

    d = second(innovation)
    v = dot(d, a[stride:-stride])
    kernel = second(step_kernel(gamma, k)) * theta
    # The history can end before the transient settles. Normalize by
    # exactly the part of the template observable at this time.
    scores = np.correlate(np.r_[v, np.zeros(len(kernel) - 1)], kernel, "valid")
    indices = np.arange(len(scores)) + 14
    count = np.clip(len(v) - indices + 14, 0, len(kernel))
    energy = np.r_[0.0, np.cumsum(kernel**2)][count]
    usable = (
        (indices >= start)
        & (energy > 0.095 * (kernel @ kernel))
        & (indices < len(innovation) - 9)
    )
    j = int(np.argmax(np.where(usable, abs(scores) / np.sqrt(energy + 1.0e-30), 0.0)))
    return (
        j + 14,
        float(scores[j] / energy[j]),
        float(np.std(d[start - stride :]) * 1.0e6),
    )


def hold(z, shift, spring, angles, r, axis):
    """Forecast the next 200 ms with fixed hinges and constant body rate."""
    gamma, k = spring[:2]
    mu = gamma * DT / 2
    h = k * DT**2
    a = angles @ axis
    g = angles @ r
    # Adjacent rotations are constant in local coordinates.
    cos = a[0] @ a[1]
    impulse = a[1] @ (g[2] - 2 * g[1] + g[0])
    out = [z[-2], z[-1]]
    for _ in range(len(a) - 1):
        out.append(
            ((2 - h) * out[-1] + (mu - cos) * out[-2] + h * shift - impulse)
            / (cos + mu)
        )
    return np.array(out[1:])
