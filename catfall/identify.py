"""Joint reconstruction from integrated joint and bearing positions on either side of capture."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares, minimize_scalar

from spindle.policy import Wait, ancestry

from .connection import decode, integrals
from .motion import HZ


def capture(obs):
    # Align the abrupt change in slope at the sample shared by both records.
    strength = np.linalg.norm(np.diff(obs, n=4, axis=0), axis=1)
    t = int(strength.argmax()) + 2
    return t, float(strength.max() / np.median(strength))


def align(free, full):
    # Delta Z = outer(conj(Delta L),Delta L)/k. Eliminate 1/k analytically.
    l, z, _ = free
    ll, zz, _ = full

    def changes(scale):
        a = scale * ll - l
        return a, scale * zz - z, np.outer(a.conj(), a)

    def objective(scale):
        _, d, p = changes(scale)
        return np.linalg.norm(d - max(0.0, np.vdot(p, d).real / np.vdot(p, p).real) * p)

    s = minimize_scalar(
        objective,
        method="bounded",
        bounds=(1.0, max(2.0, 4 * np.linalg.norm(z) / np.linalg.norm(zz))),
    ).x
    a, d, p = changes(s)
    inv = np.vdot(p, d).real / np.vdot(p, p).real
    if inv <= 0:
        raise Wait("scale")
    return s, a, 1.0 / inv


def seed(free, full):
    _, z, _ = free
    _, zz, _ = full
    s, a, k = align(free, full)
    on = abs(a) > 0.22 * max(abs(a))
    a = a * on
    f = 0.5 * (z + s * zz - np.outer(a.conj(), a) / k)
    h = f.diagonal().real
    if min(h) <= 0:
        raise Wait("inertia")
    score = abs(a) ** 2 / h
    r = int(np.argmin(np.where(on, score, np.inf)))
    t = int(np.argmax(score))
    mass = abs(f[r]) ** 2 / h
    if min(mass) <= 0:
        raise Wait("trunk")
    # Under the comparable hypothesis the overlap magnitude is fixed by the two masses.
    expected = np.sqrt(
        np.outer(h, h) * np.minimum.outer(mass, mass) / np.maximum.outer(mass, mass)
    )
    up = (abs(f) > 0.5 * expected) & (mass[None, :] > mass[:, None])
    parent = np.where(up.any(1), np.argmin(np.where(up, mass, np.inf), axis=1), -1)
    paths = ancestry(parent)
    if not paths[:, r].all() or not np.array_equal(paths[t], on) or t in parent:
        raise Wait("tree")
    u = (a[r] / k) * h / f[r].conj()
    u[on] = a[on] / k
    link = np.linalg.solve(paths.T, mass / abs(u[r]) ** 2)
    return parent, t, u, link, k


@dataclass
class Estimate:
    parent: np.ndarray
    tip: int
    axes: np.ndarray
    mass: np.ndarray
    lin: np.ndarray
    z: np.ndarray
    factor: np.ndarray
    scale: float
    residual: float
    decay: float

    @property
    def paths(self):
        return ancestry(self.parent)


def joint(x, y, n, guess):
    parent, t, u0, k0, c0 = guess
    paths = ancestry(parent)
    on = paths[t]
    j = 2 + 2 * n
    # Eliminate free L, bearing drag and the loaded home inertia.
    nuisance = np.column_stack(
        (
            np.vstack((x[:, 2:j], y[:, 2:j])),
            np.r_[x[:, 0], y[:, 0]],
            np.r_[np.zeros(len(x)), y[:, 1]],
        )
    )
    data = np.column_stack(
        (
            np.vstack((x[:, j:], y[:, j:])),
            np.vstack((np.zeros_like(x[:, 2:]), y[:, 2:])),
            np.r_[x[:, 1], np.zeros(len(y))],
        )
    )
    tri = np.linalg.qr(np.column_stack((nuisance, data)), mode="r")
    fit = tri[j:, j:]
    i, h = np.triu_indices(n)
    off = i != h
    mask = (paths[:, i] & paths[:, h]).astype(float)
    load = mask[t]
    du = np.column_stack((np.eye(n), 1j * np.eye(n)))

    def features(v, derivative=False):
        u = v[:n] + 1j * v[n : 2 * n]
        z = u[i].conj() * u[h]
        total = v[2 * n : -1] @ mask
        extra = v[-1] * load
        if not derivative:
            a = v[-1] * u * on
            f, g = z * total, z * extra
            return np.r_[f.real, f.imag[off], a.real, a.imag, g.real, g.imag[off], 1.0]
        dz = du[i].conj() * u[h, None] + u[i, None].conj() * du[h]
        free = np.column_stack(
            (dz * total[:, None], z[:, None] * mask.T, np.zeros(len(z)))
        )
        a = np.column_stack((v[-1] * on[:, None] * du, np.zeros((n, n)), u * on))
        g = np.column_stack((dz * extra[:, None], np.zeros((len(z), n)), z * load))
        return np.vstack(
            (
                free.real,
                free.imag[off],
                a.real,
                a.imag,
                g.real,
                g.imag[off],
                np.zeros(len(v)),
            )
        )

    res = least_squares(
        lambda v: fit @ features(v),
        np.r_[u0.real, u0.imag, np.maximum(k0, 1.0e-8), c0],
        jac=lambda v: fit @ features(v, True),
        x_scale="jac",
        bounds=(np.r_[np.full(2 * n, -np.inf), np.full(n + 1, 1.0e-10)], np.inf),
        max_nfev=30,
    )
    if not res.success or np.linalg.matrix_rank(res.jac) < len(res.x):
        raise Wait("fit")
    aux = np.linalg.solve(tri[:j, :j], -tri[:j, j:] @ features(res.x))
    s = aux[-1]
    if s <= 1.0:
        raise Wait("scale")
    v = res.x
    u = v[:n] + 1j * v[n : 2 * n]
    l = aux[:n] + 1j * aux[n : 2 * n] + v[-1] * u * on
    z = np.outer(u.conj(), u) * (
        (paths.T * v[2 * n : -1]) @ paths + v[-1] * np.outer(on, on)
    )
    noise = np.linalg.norm(res.fun) / np.sqrt(len(x) + len(y) - len(v) - j)
    factor = np.linalg.pinv(res.jac)[: 2 * n] * noise
    return Estimate(
        parent,
        t,
        u,
        v[2 * n : -1] / v[-1],
        l / s,
        z / s,
        factor,
        s,
        noise,
        aux[-2] * HZ,
    )


def identify(obs, t):
    n = obs.shape[1] - 1
    x = integrals(obs[: t + 1])
    y = integrals(obs[t:])
    if min(len(x), len(y)) < n * n + 2 * n + 2:
        raise Wait("short")
    free, full = decode(x, n), decode(y, n)
    if min(free[-1], full[-1]) < 1.0e-4:
        raise Wait("rank")
    return joint(x, y, n, seed(free, full))
