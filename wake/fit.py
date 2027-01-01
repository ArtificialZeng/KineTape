"""Joint mechanics with acceleration restricted to the empty period."""

import numpy as np
from scipy.optimize import least_squares

from beam.learn import integral
from cove.identify import real, reroot, sensor_rows
from moor.infer import Law
from sounding.inverse import Map
from sounding.policy import Knowledge
from spindle.policy import Wait, ancestry

from .drive import SPAN, fields


def reduce_rows(e, x, u, t, delay):
    idx, F, A, V, D = fields(x, u)
    n = len(e.w)
    drive = D[delay, :, np.arange(n)].T
    D = np.stack((A, V, drive), axis=2)
    # Keep the weak support away from the velocity jump.
    pre = idx < t - SPAN - 4
    post = idx > t + SPAN + 4
    take = (pre | post) & (idx % 6 == 0)
    S = np.column_stack([F[:, 0].real, F[:, 0].imag, F[:, 1:].real, -F[:, 1:].imag])
    S = np.column_stack([S, S * post[:, None]])
    matrices = []
    for i in range(n):
        mat = np.column_stack((D[take, i], S[take]))
        qr = np.linalg.qr(mat, mode="r")
        matrices.append(qr[3:, 3:])
    return np.stack(matrices)


def estimate(
    e, x, u, acc, contact, weight=1.0, extra=None, drive=True, *, family=False
):
    t, tip, path, d0, r0, a0, delay, scatter = contact
    n = len(e.w)
    tree = ancestry(e.parent)
    codes = np.where(tree, np.arange(n), np.where(tree.T, np.arange(n)[:, None], n))
    i, j = np.triu_indices(n)
    off = i != j
    # Rotation and shape equations use the same unknown coefficients.
    Y0 = integral(x[: t + 1])[:, 1:]
    Y1 = integral(x[t:])[:, 1:]
    Y = np.linalg.qr(np.block([[Y0, np.zeros_like(Y0)], [Y1, Y1]]), mode="r")
    S = sensor_rows(x[: len(acc) + 2], acc)
    if extra is not None:
        z, b = extra
        S1 = sensor_rows(z, b)
        S = np.block([[S, np.zeros_like(S[:, : n + 1])], [S1, -S1[:, : n + 1]]])
    mat = np.column_stack(
        (S[:, [0, n + 1]], S[:, 1 : n + 1], -S[:, n + 2], S[:, n + 3 :])
    )
    qr = np.linalg.qr(mat, mode="r")
    imu, coef = qr[2:, 2:], -np.linalg.solve(qr[:2, :2], qr[:2, 2:])
    drive_rows = reduce_rows(e, x, u, t, delay) if drive else None
    blind = not path.any() and e.alpha is None
    if blind:
        if extra is None and not family:
            raise Wait("burst")
        # Use theta, p, gamma = theta * alpha. Only the burst depends on theta.
        a0 = 0.24
        d0 /= r0
    initial = np.r_[
        e.w.real, e.w.imag, e.d, a0, d0.real, d0.imag, r0, 0.028, e.lin.real, e.lin.imag
    ]
    lo = np.r_[
        np.full(2 * n, -2.0),
        np.full(n, 0.001),
        0.01,
        -0.45,
        -0.45,
        0.00005,
        0.0,
        np.full(2 * n, -2.0),
    ]
    hi = np.r_[
        np.full(2 * n, 2.0),
        np.full(n, 50000.0),
        0.97 if blind else 1.0e4,
        0.45,
        0.45,
        200.0 if blind else 0.4,
        1.0,
        np.full(2 * n, 2.0),
    ]

    def components(par):
        w = par[:n] + 1j * par[n : 2 * n]
        d = par[2 * n : 3 * n]
        alpha, re, im, rho, spin = par[3 * n : 3 * n + 5]
        delta = re + 1j * im
        if blind:
            delta, alpha, rho = alpha * delta, rho / alpha, alpha**2 / rho
        k = np.where(path, -d, alpha) * w
        z = (w.conj()[:, None] * w) * np.append(d, -alpha)[codes]
        l = par[-2 * n : -n] + 1j * par[-n:]
        return w, d, alpha, delta, rho, k, z, l, spin

    def cost(par):
        w, _d, alpha, delta, rho, k, z, l, spin = components(par)
        dz = rho * k.conj()[:, None] * k
        dl = delta.conjugate() * k
        a = z[i, j]
        b = dz[i, j]
        y = np.concatenate(
            (
                [1.0],
                l.real,
                l.imag,
                a.real,
                a.imag[off],
                [abs(delta) ** 2 / rho + spin],
                dl.real,
                dl.imag,
                b.real,
                b.imag[off],
            )
        )
        s = (
            np.concatenate((w, [1.0]))
            if extra is None
            else np.concatenate((w, [1.0, delta], rho * k))
        )
        out = [Y @ y * 1500, real(imu @ s) * weight]
        if path.all():
            out.append([alpha - 1.0])
        if family and blind and extra is None:
            out.append([par[3 * n] - 0.24])
        if drive:
            h = np.column_stack(
                (l.real, l.imag, z.real, z.imag, dl.real, dl.imag, dz.real, dz.imag)
            )
            out.append(np.einsum("ijk,ik->ij", drive_rows, h).ravel() * 3)
        return np.concatenate(out)

    res = least_squares(
        cost, np.clip(initial, lo, hi), bounds=(lo, hi), x_scale="jac", max_nfev=28
    )
    w, d, alpha, delta, rho, k, z, l, spin = components(res.x)
    g = rho * k
    if abs(delta) < 1e-4:
        raise Wait("scale")
    s = (
        np.concatenate((w, [1.0]))
        if extra is None
        else np.concatenate((w, [1.0, delta], g))
    )
    c, _ = coef @ s
    lam = 1 + abs(delta) ** 2 / rho + spin
    law = Law(
        g / delta,
        (l + delta.conjugate() * k) / lam,
        (z + rho * k.conj()[:, None] * k) / lam,
        e.lag,
        None,
        lam,
        abs(delta) ** 2 / rho,
    )
    parent, site = reroot(e.parent, tip)
    theta = alpha * rho
    score = np.where(path, rho * d, theta * alpha / d)
    body = Map(
        parent,
        score,
        site,
        delta,
        c - delta,
        w - g,
        None if path.all() else 1 / theta - 1,
        scatter,
    )
    model = Knowledge(law, body, x[t], x[-1], len(x) / 400)
    if family:
        return model, w, d, 1 / alpha
    return model
