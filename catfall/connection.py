"""Estimate the angular momentum one-form from a polyline of positions."""

import numpy as np

from spindle.signal import unpack


def features(p, d):
    # Column order matches Spindle after replacing effort by angular momentum.
    x = p[:, 1:]
    w = d[:, :1]
    v = d[:, 1:]
    i, j = np.triu_indices(x.shape[1])
    a, b = np.triu_indices(x.shape[1], 1)
    return np.column_stack(
        (
            p[:, 0],
            w,
            2 * x * w,
            v,
            x[:, i] * x[:, j] * w * np.where(i == j, 1.0, 2.0),
            x[:, a] * v[:, b] - x[:, b] * v[:, a],
        )
    )


def integrals(obs, block=18):
    # Simpson quadrature on the interpolating cubic through four successive frames.
    a, b, c, d = obs[:-3], obs[1:-2], obs[2:-1], obs[3:]
    f = features(b, (-2 * a - 3 * b + 6 * c - d) / 6)
    f += 4 * features((-a + 9 * b + 9 * c - d) / 16, (a - 27 * b + 27 * c - d) / 24)
    f += features(c, (a - 6 * b + 3 * c + 2 * d) / 6)
    win = np.hanning(block + 2)[1:-1]
    from scipy.signal import fftconvolve

    return fftconvolve(f, win[:, None], mode="valid", axes=0)[::4] / (win.sum() * 6)


def decode(x, n):
    cols = np.r_[0, 2 : x.shape[1]]
    design = x[:, cols]
    norm = np.linalg.norm(design, axis=0)
    beta, _, _rank, s = np.linalg.lstsq(design / norm, -x[:, 1], rcond=1.0e-10)
    l, z = unpack(np.r_[0.0, 0.0, 0.0, (beta / norm)[1:]], n)
    return l, z, s[-1]
