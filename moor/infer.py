"""Estimate the shared cargo law without choosing any mass fraction or tree."""

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares

from catfall.connection import decode, integrals
from catfall.identify import align
from catfall.motion import HZ
from spindle.policy import Wait
from spindle.signal import unpack


@dataclass
class Law:
    cargo: np.ndarray
    lin: np.ndarray
    z: np.ndarray
    lag: np.ndarray
    factor: np.ndarray
    inertia: float
    added: float


def lag_times(pos, cmd):
    """Low-frequency reference lead, including the hidden delay."""
    ref = gaussian_filter1d(cmd, 10.0, axis=0)
    y = gaussian_filter1d(pos, 10.0, axis=0)
    dy = np.gradient(y, axis=0) * HZ
    return np.clip(
        np.sum((ref - y) * dy, axis=0) / np.maximum(np.sum(dy**2, axis=0), 1.0e-12),
        0.0,
        0.09,
    )


def estimate(obs, t, commands):
    n = obs.shape[1] - 1
    x, y = integrals(obs[: t + 1]), integrals(obs[t:])
    if min(len(x), len(y)) < n * n + 2 * n + 6:
        raise Wait("short")
    first, later = decode(x, n), decode(y, n)
    if min(first[-1], later[-1]) < 0.001:
        raise Wait("rank")
    _, a, k = align(first, later)
    # Project out common free linear and quadratic terms, and loaded inertia.
    j = n * n + 2 * n + 1
    nuisance = np.column_stack(
        (np.vstack([x[:, 2:], y[:, 2:]]), np.r_[np.zeros(len(x)), y[:, 1]])
    )
    data = np.column_stack(
        (
            np.vstack([np.zeros_like(x[:, 2:]), y[:, 2:]]),
            np.r_[x[:, 1], np.zeros(len(y))],
        )
    )
    tri = np.linalg.qr(np.column_stack((nuisance, data)), mode="r")
    r = tri[j:, j:]
    i, h = np.triu_indices(n)
    off = i != h
    db = np.column_stack([np.eye(n), 1j * np.eye(n)])

    def vector(v, derivative=False):
        b = v[:n] + 1j * v[n : 2 * n]
        z = b[i].conj() * b[h]
        if not derivative:
            return np.r_[v[-1] * np.r_[b.real, b.imag, z.real, z.imag[off]], 1.0]
        dz = db[i].conj() * b[h, None] + b[i, None].conj() * db[h]
        jac = np.column_stack((v[-1] * np.vstack((db, dz)), np.r_[b, z]))
        return np.vstack(
            (
                jac[:n].real,
                jac[:n].imag,
                jac[n:].real,
                jac[n:].imag[off],
                np.zeros(len(v)),
            )
        )

    res = least_squares(
        lambda v: r @ vector(v),
        np.r_[a.real / k, a.imag / k, k],
        jac=lambda v: r @ vector(v, True),
        x_scale="jac",
        max_nfev=40,
    )
    if not res.success or res.x[-1] <= 0 or np.linalg.matrix_rank(res.jac) < len(res.x):
        raise Wait("fit")
    delta = vector(res.x)
    aux = np.linalg.solve(tri[:j, :j], -tri[:j, j:] @ delta)
    if aux[-1] < 1.0 + 0.99 * res.x[-1]:
        raise Wait("inertia")
    lin, z = unpack(np.r_[np.zeros(3), (aux[:-1] + delta[:-1]) / aux[-1]], n)
    residual = np.linalg.norm(res.fun) / np.sqrt(len(x) + len(y) - len(res.x) - j)
    factor = np.linalg.pinv(res.jac)[: 2 * n] * residual
    b = res.x[:n] + 1j * res.x[n : 2 * n]
    return Law(
        b,
        lin,
        z,
        lag_times(obs[:, 1:], commands),
        factor,
        float(aux[-1]),
        float(res.x[-1]),
    )
