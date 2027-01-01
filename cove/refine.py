"""Fit the same mass tree to all angular and inertial readings on both sides of pickup."""

import numpy as np
from scipy.optimize import least_squares

from catfall.connection import integrals
from moor.infer import Law
from sounding.inverse import Map
from spindle.policy import Wait, ancestry

from .identify import real, sensor_rows


def joint(e, law, body, x, a, t, *, angular=integrals, sensor_end=None):
    pre, post = x[: t + 1], x[t:]
    Y0, Y1 = angular(pre)[:, 1:], angular(post)[:, 1:]
    S0, S1 = sensor_rows(pre, a[: t - 1]), sensor_rows(x[t:sensor_end], a[t:])

    # Project out common home moments, constant offset and accelerometer bias.
    def qr(X, Y):
        r = np.linalg.qr(np.column_stack((X, Y)), mode="r")
        p = X.shape[1]
        return r[p:, p:], -np.linalg.solve(r[:p, :p], r[:p, p:])

    n = len(e.w)
    end = 1 + 2 * n
    yaw, lin = qr(
        np.vstack((Y0[:, 1:end], Y1[:, 1:end])),
        np.block(
            [
                [
                    Y0[:, end:],
                    np.zeros_like(Y0[:, 1:]),
                    Y0[:, :1],
                    np.zeros_like(Y0[:, :1]),
                ],
                [Y1[:, end:], Y1[:, 1:], Y1[:, :1], Y1[:, :1]],
            ]
        ),
    )
    imu, offset = qr(
        np.vstack((S0[:, [0, -2]], S1[:, [0, -2]])),
        np.block(
            [
                [S0[:, 1:-2], np.zeros_like(S0[:, :-2]), -S0[:, -1:]],
                [S1[:, 1:-2], -S1[:, :-2], -S1[:, -1:]],
            ]
        ),
    )
    i, j = np.triu_indices(n)
    off = i != j
    tree = ancestry(e.parent)
    codes = np.where(tree, np.arange(n), np.where(tree.T, np.arange(n)[:, None], n))[
        i, j
    ]
    on = ancestry(body.parent)[body.site] if body.site >= 0 else np.zeros(n, dtype=bool)

    def vectors(z):
        w = z[:n] + 1j * z[n : 2 * n]
        d = z[2 * n : 3 * n]
        alpha, re, im, rho, extra = z[-5:]
        delta = re + 1j * im
        g = np.where(on, -d, alpha) * rho * w
        product = w[i].conj() * w[j] * np.append(d, -alpha)[codes]
        dz = g[i].conj() * g[j] / rho
        dl = delta.conjugate() * g / rho
        yvec = np.concatenate(
            (
                product.real,
                product.imag[off],
                dl.real,
                dl.imag,
                dz.real,
                dz.imag[off],
                [1.0, abs(delta) ** 2 / rho + extra],
            )
        )
        svec = np.concatenate((w, [delta], g, [1.0]))
        return yvec, svec

    rho = abs(body.delta) ** 2 / law.added
    start = np.r_[
        e.w.real,
        e.w.imag,
        e.d,
        e.alpha or (1 / (1 + body.h) / rho if body.h else 1.0),
        body.delta.real,
        body.delta.imag,
        rho,
        law.inertia - 1 - law.added,
    ]

    def cost(z):
        y, s = vectors(z)
        return np.concatenate(
            (yaw @ y * 30000, real(imu @ s), [z[-5] - 1 if on.all() else 0.0])
        )

    lo = np.r_[
        np.full(2 * n, -2.0), np.full(n, 0.001), 0.01, -0.45, -0.45, 0.00005, 0.0
    ]
    hi = np.r_[np.full(2 * n, 2.0), np.full(n, 50000.0), 1.0e4, 0.45, 0.45, 0.4, 1.0]
    sol = least_squares(
        cost, np.clip(start, lo, hi), x_scale="jac", bounds=(lo, hi), max_nfev=22
    )
    y, s = vectors(sol.x)
    c, _ = offset @ s
    l = lin @ y
    w, delta, g = s[:n], s[n], s[n + 1 : -1]
    d = sol.x[2 * n : 3 * n]
    alpha, rho = sol.x[-5], sol.x[-2]
    theta = alpha * rho
    if not on.all() and not 0.01 < theta < 0.97:
        raise Wait("fraction")
    if abs(delta) < 0.001:
        raise Wait("scale")
    h = None if on.all() else 1 / theta - 1
    score = np.where(on, rho * d, theta * alpha / d)
    model = Map(body.parent, score, body.site, delta, c - delta, w - g, h, body.scatter)
    z = np.zeros((n, n), complex)
    z[i, j] = w[i].conj() * w[j] * np.append(d, -alpha)[codes]
    z[j, i] = z[i, j].conj()
    lam = 1 + y[-1]
    ll = l[:n] + 1j * l[n:] + delta.conjugate() * g / rho
    return Law(
        g / delta,
        ll / lam,
        (z + np.outer(g.conj(), g) / rho) / lam,
        e.lag,
        None,
        lam,
        abs(delta) ** 2 / rho,
    ), model
