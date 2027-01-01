"""Build a linear spatial measurement from time samples, then drop its phase."""

import numpy as np
from scipy.signal import fftconvolve

from catfall.motion import HZ
from spindle.policy import Wait, ancestry


def weights(obs, i):
    rot = np.exp(1j * obs[:, 0])
    disp = rot[:, None] * np.column_stack((np.ones(len(rot)), obs[:, 1:]))
    fields = np.column_stack((rot[1:-1], np.diff(disp, n=2, axis=0) * HZ**2))
    win = np.hanning(51)[1:-1] ** 2
    win /= win.sum()
    F = fftconvolve(fields, win[:, None], mode="valid", axes=0)
    target = F[:, 2 + i]
    M = np.delete(F, 2 + i, axis=1)
    r = target - M @ np.linalg.lstsq(M, target, rcond=1e-10)[0]
    if np.linalg.norm(r) < 1e-6:
        raise Wait("excitation")
    return np.convolve(r / np.vdot(target, r), win) * rot[1:-1].conj()


def plan(parent, obs, f):
    candidates = []
    for j in np.flatnonzero(ancestry(parent).all(axis=0)):
        i = int(j)
        w = weights(obs, i)
        gain = abs(f.ruler(i, f.high) - f.ruler(i, f.low)) / np.linalg.norm(w)
        candidates.append((gain, i, w))
    if not candidates or max(candidates)[0] < 1e-6:
        raise Wait("no common measurement")
    return max(candidates)


def alphabet(a, b, distance, tol):
    """Minimum number of messages for an aligned interval of positive gains."""
    ratio = max(a, b) / min(a, b)
    if distance <= tol or ratio <= 1.0:
        return 1
    return max(
        1,
        int(
            np.ceil(np.log(ratio) / np.log((distance + tol) / (distance - tol)) - 1e-12)
        ),
    )


def bins(f, bits):
    """x increases from low to high. The cargo gain can go either way."""
    if f.low == f.high:
        return np.array([f.low, f.high])
    a, b = abs(f.gain(f.low)), abs(f.gain(f.high))
    g = np.geomspace(a, b, 2**bits + 1)
    return f.low + (g - a) / (b - a) * (f.high - f.low)


def thresholds(f, i, bits):
    edges = bins(f, bits)
    a, b = f.ruler(i, f.low), f.ruler(i, f.high)
    if b <= a:
        raise Wait("constant ruler")
    return a + (b - a) * (edges[1:-1] - f.low) / (f.high - f.low)


def midpoint(f, bits, code):
    lo, hi = bins(f, bits)[code : code + 2]
    return f.select(0.5 * (lo + hi))
