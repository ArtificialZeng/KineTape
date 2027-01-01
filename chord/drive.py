"""Infer normalized motor coefficients from empty motion using virtual moments."""

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import minimize_scalar
from scipy.signal import lfilter

from pivot.geometry import motion
from weave.identify import matvec, record

from .metric import tensor

DT = 0.002


def derivative(x):
    return (
        np.roll(x, 2, 0)
        - 8 * np.roll(x, 1, 0)
        + 8 * np.roll(x, -1, 0)
        - np.roll(x, -2, 0)
    ) / (12 * DT)


def torques(model, z, raw):
    q, R, _ = record(raw)
    Q, ell, order = motion(model, q, R)
    P, _c, _h, w = model
    n = len(P)
    I = tensor(z[: 6 * (n + 1)].reshape(-1, 6) / z[-10])
    o = z[6 * (n + 1) : -10].reshape(-1, 3) / z[-10]
    e = matvec(Q, ell)
    S = Q.swapaxes(-1, -2) @ derivative(Q)
    S = 0.5 * (S - S.swapaxes(-1, -2))
    spin = matvec(Q @ I, S[:, :, [2, 0, 1], [1, 2, 0]])
    x = np.zeros_like(e)
    x[:, -1] = -e.sum(1)
    offsets = matvec(Q[:, :-1], o)
    for j in order[1:]:
        x[:, j] = x[:, P[j]] + Q[:, P[j]] @ o[j] - offsets[:, j]
    force = derivative(e)
    moment = np.cross(x, force) + np.cross(e, derivative(x)) + spin
    for j in order[:0:-1]:
        if P[j] != -1:
            force[:, P[j]] += force[:, j]
            moment[:, P[j]] += moment[:, j]
    T = derivative(moment[:, :-1]) - np.cross(
        x[:, :-1] + offsets, derivative(force[:, :-1])
    )
    return (matvec(Q[:, :-1], w) * T).sum(2)


def fit_drives(model, z, raw, command):
    q = raw[0]

    def filt(x):
        return gaussian_filter1d(x, 6, axis=0)[32:-32:3]

    target = filt(torques(model, z, raw))
    position = filt(q)
    speed = filt(derivative(q))
    accel = filt(derivative(derivative(q)))

    def solve(j, tau):
        a = np.exp(-DT / tau)
        act = lfilter([0.0, 1 - a], [1.0, -a], command[:, j])
        delta = (1 - a) ** 2 / 3
        raw = command[:, j] - act
        act = act + delta * 0.5 * (raw + np.roll(raw, 1))
        U = np.column_stack((filt(act) - position[:, j], -speed[:, j], -accel[:, j]))
        t = target[:, j]
        res = np.linalg.lstsq(U, t, rcond=None)[0]
        return np.linalg.norm(t - U @ res) / np.linalg.norm(t), res

    result = []
    for j in range(q.shape[1]):
        lag = minimize_scalar(
            lambda t, j=j: solve(j, t)[0],
            bounds=(0.004, 0.08),
            method="bounded",
            options={"xatol": 1.0e-8},
        ).x
        err, param = solve(j, lag)
        result.append(np.r_[param, lag, err])
    return np.array(result)
