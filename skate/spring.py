"""Recover hidden relative spring dynamics and a single rest-position change."""

import numpy as np
from scipy.linalg import solve_banded
from scipy.optimize import least_squares

from pivot.geometry import motion
from weave.identify import dd, matvec, record, skew

DT = 0.002


def design(model, geo, raw, bias, path):
    q, R, d = record(raw, bias)
    Q, ell, _ = motion(model, q, R)
    delta = matvec(Q, ell).sum(1) - model[1]
    L = sum((Q[:, model[0][i]] - Q[:, i]) @ geo[0][i] for i in path)
    S = Q[:, path[-1]]
    G = np.concatenate(((L - delta)[:, :, None], S - np.eye(3)), axis=2)
    return G, S, -d - delta


def dot(x, y):
    return np.einsum("ti,ti->t", x, y)


def step_fit(C, x):
    # Penalize deviation from any single persistent step.
    n = len(x)
    A = np.column_stack([np.ones(n), C])
    candidates = np.arange(20, n - 35)
    inv = np.linalg.pinv(A.T @ A)
    B = np.cumsum(A[::-1], axis=0)[::-1][candidates]
    v = x - A @ (inv @ (A.T @ x))
    r = np.cumsum(v[::-1])[::-1][candidates]
    f = n - candidates - dot(B, B @ inv)
    i = np.argmax(r * r / np.maximum(f, 1.0e-9))
    size = r[i] / f[i]
    return candidates[i], size, inv @ (A.T @ x - B[i] * size)


def guess(G, S, Y, theta, p, axis, omega, c):
    a = S @ axis
    x = np.r_[theta, theta * p]
    t = DT * np.arange(len(a))
    g = G @ x
    z = dot(a, Y - g + np.cross(omega, theta * (p - c)) * t[:, None])
    stride = 4
    acc = (
        -dot(
            a[stride:-stride],
            Y[2 * stride :] + Y[: -2 * stride] - 2 * Y[stride:-stride],
        )
        / (stride * DT) ** 2
    )
    vel = (z[2 * stride :] - z[: -2 * stride]) / (2 * stride * DT)
    ix, step, (_, gamma, k) = step_fit(np.column_stack((vel, z[stride:-stride])), acc)
    k = np.clip(k, 40.0, 2600.0)
    gamma = np.clip(gamma, 3.0, 130.0)
    return gamma, k, ix + stride, step / k


def identify(model, geo, raw, bias, load, omega):
    _, theta, path, p, u, *_ = load
    G, S, Y = design(model, geo, raw, bias, path)
    c = model[1]
    gamma, k, at, amp = guess(G, S, Y, theta, p, u, omega, c)
    n = len(G)
    H = np.diff(G, n=2, axis=0)
    T = np.arange(n)
    basis = np.linalg.svd(u[None])[2][1:].T
    initial = np.column_stack((-np.cross(omega, c), skew(omega)))

    def evaluate(params, details=False):
        x = params[:4]
        u0 = u + basis @ params[4:6]
        norm = np.linalg.norm(u0)
        ax = u0 / norm
        a = S @ ax
        b = a[1:-1]
        gamma, k = np.exp(params[6:8])
        at, amp = params[-2:]
        push = np.clip(T[1:-1] - at + 0.5, 0.0, 1.0)
        mu = gamma * DT / 2
        h = k * DT**2
        ab = np.zeros((3, n))
        ab[0, :2] = 1.0
        ab[0, 2:] = dot(b, a[2:]) + mu
        ab[1, 1:-1] = h - 2
        ab[2, :-2] = dot(b, a[:-2]) - mu

        def solve(y):
            return solve_banded((2, 0), ab, y, check_finite=False)

        D = G[1] - G[0] - DT * initial
        y = np.r_[0.0, -a[0] @ D @ x, h * amp * push - dot(b, H @ x)]
        z = solve(y)
        pred = G @ x + z[:, None] * a
        if details:
            return ax, gamma, k, at, amp / x[0], z / x[0], pred
        grad = S @ ((basis - ax[:, None] * (ax @ basis)) / norm)
        rhs = np.zeros((n, len(params)))
        rhs[1, :4] = -a[0] @ D
        rhs[1, 4:6] = -grad[0].T @ D @ x
        rhs[2:, :4] = -np.einsum("ti,tij->tj", b, H)
        rhs[2:, 4:6] = -np.einsum(
            "ti,tij->tj",
            H @ x + a[2:] * z[2:, None] + a[:-2] * z[:-2, None],
            grad[1:-1],
        ) - np.einsum(
            "ti,tij->tj",
            b,
            grad[2:] * z[2:, None, None] + grad[:-2] * z[:-2, None, None],
        )
        rhs[2:, 6] = mu * (z[:-2] - z[2:])
        rhs[2:, 7] = h * (amp * push - z[1:-1])
        rhs[2:, 8] = -h * amp * ((push > 0) & (push < 1))
        rhs[2:, 9] = h * push
        dz = solve(rhs)
        J = a[:, :, None] * dz[:, None, :]
        J[:, :, :4] += G
        J[:, :, 4:6] += grad * z[:, None, None]
        return dd(pred - Y, 17).ravel() * 1.0e6, dd(J, 17).reshape(
            -1, len(params)
        ) * 1.0e6

    x = np.r_[theta, theta * p, 0.0, 0.0, np.log([gamma, k]), at, amp]
    cache = {}

    def fun(x):
        if "x" not in cache or not np.array_equal(x, cache["x"]):
            cache.update(x=x.copy(), r=evaluate(x))
        return cache["r"]

    res = least_squares(
        lambda x: fun(x)[0],
        x,
        jac=lambda x: fun(x)[1],
        x_scale="jac",
        bounds=(
            np.r_[0.02, [-np.inf] * 5, np.log([0.8, 10]), 4.0, -0.10],
            np.r_[0.8, [np.inf] * 5, np.log([180.0, 5000.0]), n - 5.0, 0.1],
        ),
        max_nfev=24,
        ftol=1.0e-8,
    )
    theta = res.x[0]
    p = res.x[1:4] / theta
    ax, gamma, k, at, amp, z, _pred = evaluate(res.x, True)
    w = model[-1]
    h = np.zeros_like(w)
    h[path] = np.cross(w[path], p - geo[0][path])
    return (
        (np.std(res.fun), theta, path, p, ax, load[-2], h),
        (gamma, k, at, amp, z),
        res,
    )
