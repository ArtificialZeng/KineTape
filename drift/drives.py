"""Resolve secondary lag minima in the servo inverse problem."""

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import minimize_scalar
from scipy.signal import lfilter

from chord.drive import DT, derivative, torques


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
        grid = np.linspace(0.004, 0.08, 39)
        j0 = min(range(len(grid)), key=lambda i: solve(j, grid[i])[0])
        lag = minimize_scalar(
            lambda t, j=j: solve(j, t)[0],
            bounds=(grid[max(0, j0 - 1)], grid[min(len(grid) - 1, j0 + 1)]),
            method="bounded",
            options={"xatol": 1.0e-8},
        ).x
        err, param = solve(j, lag)
        result.append(np.r_[param, lag, err])
    return np.array(result)
