"""Use the unloaded sensor as root. Locate the cargo by the small change after pickup."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import fftconvolve

from catfall.connection import integrals
from catfall.motion import HZ
from moor.infer import Law, lag_times
from sounding.inverse import Map
from spindle.policy import Wait, ancestry
from spindle.signal import unpack

LIMIT = 8 * 9.80665


def sensor_rows(z, a, indexed=False):
    rot = np.exp(1j * z[:, 0])
    d = (
        np.diff(
            rot[:, None] * np.column_stack([np.ones(len(z)), z[:, 1:]]), n=2, axis=0
        )
        * HZ**2
    )
    saturated = np.maximum(abs(a.real), abs(a.imag)) >= LIMIT - 1.0e-8
    cols = np.column_stack((d, rot[1:-1], rot[1:-1] * a))
    w = np.hanning(37)[1:-1] ** 2
    if len(cols) < len(w) + 50:
        raise Wait("short")
    valid = np.convolve(saturated.astype(int), np.ones(len(w)), mode="valid") == 0
    data = fftconvolve(cols, w[:, None] / w.sum(), mode="valid", axes=0)[::5]
    if indexed:
        return data[valid[::5]], (18 + 5 * np.arange(len(data)))[valid[::5]]
    return data[valid[::5]]


def root_tree(z, w):
    gram = (z / np.outer(w.conj(), w)).real
    d = gram.diagonal()
    if min(d) <= 0:
        raise Wait("diagonal")
    order = np.argsort(d)
    off = gram[gram < 0]
    alpha = -np.median(off) if len(off) else 1.0
    parent = np.full(len(w), -1)
    paths = {-1: np.zeros(len(w), dtype=bool)}
    for i, j in enumerate(order):
        earlier = order[:i]
        choices = np.r_[-1, earlier]
        mask = np.array([paths[k][earlier] for k in choices])
        target = np.where(mask, d[earlier], -alpha)
        err = (target - gram[j, earlier]) * abs(w[earlier])
        parent[j] = choices[np.argmin(np.sum(err**2, axis=1))]
        paths[j] = paths[parent[j]].copy()
        paths[j][j] = True
    P = ancestry(parent)
    disjoint = ~(P | P.T)
    if disjoint.any():
        weights = abs(np.outer(w, w)[disjoint]) ** 2
        alpha = -float(np.average(gram[disjoint], weights=weights))
        if alpha <= 0:
            raise Wait("disjoint")
    else:
        alpha = None
    return parent, d, alpha


def reroot(parent, tip):
    """Change the root from the inertial package to the inferred cargo link."""
    out = parent.copy()
    prev = -1
    flips = {}
    while tip != -1:
        out[parent == tip] = prev
        flips[tip] = prev
        prev = tip
        tip = parent[tip]
    out[parent == -1] = prev
    for edge, new in flips.items():
        out[edge] = new
    return out, int(prev)


@dataclass
class Empty:
    parent: np.ndarray
    d: np.ndarray
    alpha: float | None
    w: np.ndarray
    c: complex
    bias: complex
    lin: np.ndarray
    z: np.ndarray
    lag: np.ndarray
    rank: float


def empty(pos, acc, cmd):
    n = pos.shape[1] - 1
    rows = sensor_rows(pos, acc)
    x, _, rank, _ = np.linalg.lstsq(rows[:, :-1], rows[:, -1], rcond=1e-9)
    if rank != n + 2 or min(abs(x[1:-1])) < 1e-6:
        raise Wait("sensor")
    c, w, bias = x[0], x[1:-1], x[-1]
    D = integrals(pos)
    nlin = D[:, 2 : 2 + 2 * n]
    i, j = np.triu_indices(n)
    ij = i != j
    g = w[i].conj() * w[j]
    phase = D[:, 2 + 2 * n : 2 + 2 * n + len(i)] * g.real
    phase[:, ij] += D[:, 2 + 2 * n + len(i) :] * g.imag[ij]
    design = np.column_stack((nlin, phase))
    norm = np.linalg.norm(design, axis=0)
    coeff, _, _, sing = np.linalg.lstsq(design / norm, -D[:, 1], rcond=1.0e-10)
    est = coeff[2 * n :] / norm[2 * n :]
    z = np.zeros((n, n), complex)
    z[i, j] = est * g
    z[j, i] = z[i, j].conj()
    parent, d, alpha = root_tree(z, w)
    tree = ancestry(parent)
    codes = np.where(tree, np.arange(n), np.where(tree.T, np.arange(n)[:, None], n))
    gram = np.outer(w.conj(), w)
    basis = np.array(
        [
            pack(np.zeros(n, dtype=complex), gram * (codes == i))
            for i in range(n + int(alpha is not None))
        ]
    )
    design = np.column_stack((D[:, 2 : 2 + 2 * n], D[:, 2:] @ basis.T))
    scales = np.linalg.norm(design, axis=0)
    fit = np.linalg.lstsq(design / scales, -D[:, 1], rcond=1.0e-9)[0] / scales

    # Momentum and accelerometer columns share the same complex metric slopes.
    # Eliminate arbitrary linear terms before jointly refining these slopes.
    def reduce(mat, features):
        all_rows = np.column_stack((mat, features))
        r = np.linalg.qr(all_rows, mode="r")
        size = mat.shape[1]
        return r[size:, size:], -np.linalg.solve(r[:size, :size], r[:size, size:])

    R, T = reduce(D[:, 2 : 2 + 2 * n], np.column_stack((D[:, 2 + 2 * n :], D[:, 1])))
    S, H = reduce(rows[:, [0, -2]], np.column_stack((rows[:, 1:-2], -rows[:, -1])))
    i, j = np.triu_indices(n)
    off = i != j

    def evaluate(x):
        slopes = x[:n] + 1j * x[n : 2 * n]
        g = np.r_[x[2 * n :], 0.0]
        val = slopes[i].conj() * slopes[j] * g[codes[i, j]]
        return np.r_[val.real, val.imag[off], 1.0], np.r_[slopes, 1.0]

    def residual(x):
        a, b = evaluate(x)
        return np.r_[R @ a * 42000, real(S @ b)]

    sol = least_squares(
        residual, np.r_[w.real, w.imag, fit[2 * n :]], x_scale="jac", max_nfev=18
    )
    a, b = evaluate(sol.x)
    c, bias = H @ b
    w = b[:-1]
    d = sol.x[2 * n : 3 * n]
    if alpha is not None:
        alpha = -sol.x[-1]
    lin, z = unpack(np.r_[0.0, 0.0, 0.0, T @ a, a[:-1]], n)
    if min(d) <= 0 or (alpha is not None and alpha <= 0):
        raise Wait("metric")
    return Empty(
        parent,
        d,
        alpha,
        w,
        c,
        bias,
        lin,
        z,
        lag_times(pos[:, 1:], cmd),
        float(sing[-1]),
    )


def real(x):
    return np.concatenate((x.real, x.imag), axis=0)


def pack(l, z):
    i, j = np.triu_indices(len(l))
    x = z[i, j]
    return np.r_[l.real, l.imag, x.real, x.imag[i != j]]


def locate(e, pos, acc):
    rows = sensor_rows(pos, acc)
    if len(rows) < 30:
        raise Wait("short")
    free = rows[:, :-1] @ np.r_[e.c, e.w, e.bias]
    response = real(free - rows[:, -1])
    n = len(e.w)
    paths = np.vstack((ancestry(e.parent), np.zeros(n, bool)))
    mats = real(rows[:, 1:-2] * e.w)
    base = real(rows[:, 0])
    best = None
    for tip, path in enumerate(paths):
        on = -mats[:, path] @ e.d[path]
        off = mats[:, ~path].sum(axis=1)
        A = np.column_stack((base, real(1j * rows[:, 0]), on, off))
        fit = np.linalg.lstsq(A, response, rcond=1e-10)[0]
        error = np.linalg.norm(A @ fit - response)
        if (path.any() and fit[2] <= 0) or (not path.all() and fit[3] <= 0):
            continue
        if best is None or error < best[0]:
            best = error, tip if tip < n else -1, fit, A
    if best is None:
        raise Wait("support")
    error, tip, fit, A = best
    path = paths[tip]
    theta = fit[3] if not path.all() else 0.25
    rho = fit[2] if path.any() else theta / (e.alpha or 40.0)
    # Project the weak acceleration and momentum residuals before fitting.
    sensor = np.linalg.qr(np.column_stack((A, -response)), mode="r")
    D = integrals(pos)
    fixed = D[:, 1] + D[:, 2:] @ pack(e.lin, e.z)
    v0 = -path.astype(float) * e.d * e.w
    v1 = (~path) * e.w
    linear = np.column_stack(
        [D[:, 2:] @ pack(v, np.zeros_like(e.z)) for v in [v0, -1j * v0, v1, -1j * v1]]
    )
    quad = np.column_stack(
        [
            D[:, 2:] @ pack(np.zeros(n, complex), m)
            for m in (
                np.outer(v0.conj(), v0),
                np.outer(v1.conj(), v1),
                np.outer(v0.conj(), v1) + np.outer(v1.conj(), v0),
            )
        ]
    )
    yaw = np.linalg.qr(np.column_stack((linear, quad, D[:, 1], fixed)), mode="r")

    def residual(x):
        a, b, f, t, r = x
        alpha = e.alpha or t / f
        mom = yaw @ np.array([a, b, a * alpha, b * alpha, f, t * alpha, t, r, 1.0])
        imu = sensor @ np.array([a, b, f, t, 1.0])
        if e.alpha:
            return np.r_[mom * 27000, imu, (t - e.alpha * f) * 2.0e4]
        if path.all():
            return np.r_[mom * 27000, imu, t - 0.25]
        return np.r_[mom * 27000, imu]

    start = np.r_[fit[:2], rho, theta, 0.12]
    lower = np.array([-0.6, -0.6, 1.0e-5, 0.01, 0.0001])
    upper = np.array([0.6, 0.6, 0.2, 0.95, 1.5])
    sol = least_squares(
        residual,
        np.clip(start, lower, upper),
        x_scale="jac",
        bounds=(lower, upper),
        max_nfev=80,
    )
    if not sol.success:
        raise Wait("fit")
    a, b, rho, theta, r = sol.x
    delta = a + 1j * b
    change = v0 * rho + v1 * theta
    if abs(delta) < 1e-5:
        raise Wait("scale")
    parent, site = reroot(e.parent, tip)
    s = np.where(path, rho * e.d, theta**2 / (rho * e.d))
    h = None if path.all() else 1 / theta - 1
    model = Map(
        parent,
        s,
        site,
        delta,
        e.c - delta,
        e.w - change,
        h,
        float(error / np.sqrt(len(response))),
    )
    law = Law(
        change / delta,
        (e.lin + delta.conjugate() * change / rho) / (1 + r),
        (e.z + np.outer(change.conj(), change) / rho) / (1 + r),
        e.lag,
        None,
        1 + r,
        abs(delta) ** 2 / rho,
    )
    return law, model


def change_point(e, pos, acc):
    """Fit the lost acceleration in the last second. Find the onset of this change."""
    from sounding.policy import detect

    rows, centers = sensor_rows(pos, acc, indexed=True)
    residual = rows[:, :-1] @ np.r_[e.c, e.w, e.bias] - rows[:, -1]
    last = centers >= len(pos) - HZ
    if last.sum() < len(e.w) + 2:
        raise Wait("coverage")
    design = rows[:, :-2]
    model = np.linalg.lstsq(design[last], residual[last], rcond=1e-9)[0]
    shift = design @ model
    gain = abs(residual) ** 2 - abs(residual - shift) ** 2
    coarse = centers[np.argmin(np.cumsum(gain))]
    start, end = max(0, coarse - 22), min(len(pos), coarse + 28)
    i, signal = detect(pos[start:end], acc[start : end - 2])
    event = i + start if signal >= 3.0 else coarse + 2
    return int(event), float(signal), int(coarse)
