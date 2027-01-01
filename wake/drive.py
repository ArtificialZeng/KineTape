"""Calibrate hidden position drives from empty motion and read their loaded residual."""

import numpy as np
from scipy.signal import fftconvolve

from catfall.motion import HZ

SPAN = 20


def fields(x, u):
    # Center at a pose sample. Command k was held in the interval ending at k.
    r = np.exp(1j * x[:, 0])
    q = x[:, 1:]
    z = np.column_stack((r, r[:, None] * q))

    def diff(v, order):
        a, b, c, d, e, f, g = (v[j : len(v) - 6 + j] for j in range(7))
        if order == 1:
            return ((g - a) - 9 * (f - b) + 45 * (e - c)) * (HZ / 60)
        return (2 * (a + g) - 27 * (b + f) + 270 * (c + e) - 490 * d) * (HZ**2 / 180)

    t = np.arange(-SPAN, SPAN + 1)
    w = np.cos(np.pi * t / (2 * SPAN)) ** 6
    w /= w.sum()

    def filt(v):
        return fftconvolve(v, w[:, None], mode="valid", axes=0)

    # Exact box integrals of the same trigonometric window.
    k = t[:-1] + 0.5
    b = np.ones_like(k) * 10.0
    for j, c in enumerate((15.0, 6.0, 1.0), 1):
        b += c * np.cos(np.pi * j * k / SPAN) * np.sinc(j / (2 * SPAN))
    v = fftconvolve(
        np.pad(u, ((8, 0), (0, 0))), b[:, None] / b.sum(), mode="valid", axes=0
    )
    idx = np.arange(SPAN + 3, len(x) - SPAN - 3)
    inputs = np.array([v[idx + 9 - SPAN - j] for j in range(8)])
    F = filt(diff(z, 2) * r[3:-3, None].conj())
    return (
        idx,
        F,
        filt(diff(q, 2)),
        filt(diff(q, 1)),
        filt(q[3:-3])[None, :, :] - inputs,
    )


def response(F, l, z):
    return (F[:, :1] * l.conj() + F[:, 1:] @ z.T).real


def delays(rows, l, z, end):
    centers, F, acc, vel, drive = rows
    j = centers < end - SPAN - 3
    force = response(F[j], l, z)
    best = []
    for i, t in enumerate(force.T):
        options = []
        for k in range(8):
            M = np.column_stack((acc[j, i], vel[j, i], drive[k, j, i]))
            fit = np.linalg.lstsq(M, -t, rcond=None)[0]
            options.append((np.linalg.norm(M @ fit + t), k, fit))
        best.append(min(options, key=lambda v: v[0]))
    return np.array([v[1] for v in best]), np.array([v[2] for v in best])


def reactions(rows, delay, scales, l, z):
    _idx, F, acc, vel, drive = rows
    f = drive[delay, :, np.arange(len(delay))].T
    return (
        response(F, l, z) + acc * scales[:, 0] + vel * scales[:, 1] + f * scales[:, 2]
    )
