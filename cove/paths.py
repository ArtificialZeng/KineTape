"""Internal excitation, transport and range alignment on a moving cargo path."""

import numpy as np
from scipy.interpolate import CubicSpline

from catfall.motion import HZ, smooth
from moor.plan import xy
from spindle.policy import Wait


def inverse(b):
    A = xy(b).T
    if np.linalg.matrix_rank(A) != 2:
        raise Wait("rank")
    return np.linalg.pinv(A)


def lift(e, y, W, phi, V):
    """Integrate the yaw required by zero angular momentum and a world path."""
    step = np.diff(y, axis=0)
    mid = 0.5 * (y[1:] + y[:-1])
    dw = np.diff(W)
    w = 0.5 * (W[1:] + W[:-1])
    a = np.full(len(w), phi)
    for _ in range(28):
        rot = np.exp(-1j * a)
        q = mid + xy(rot * w - 1) @ V.T
        v = xy(-1j * rot * w) @ V.T
        base = step + xy(rot * dw) @ V.T
        B = e.lin.imag + q @ e.z.imag
        I = 1 + 2 * q @ e.lin.real + (q * (q @ e.z.real)).sum(axis=1)
        den = I + (B * v).sum(axis=1)
        if min(den / I) < 0.12:
            raise Wait("pole")
        dphi = -(base * B).sum(axis=1) / den
        end = phi + np.cumsum(dphi)
        next_a = end - 0.5 * dphi
        if max(abs(next_a - a)) < 1.0e-8:
            angles = np.r_[phi, end]
            return y + xy(W * np.exp(-1j * angles) - 1) @ V.T, end[-1]
        a = next_a
    raise Wait("integral")


def refs(e, path, duration):
    if abs(path).max() > 0.99:
        raise Wait("travel")
    base = CubicSpline(np.linspace(0.0, duration, len(path)), path, bc_type="clamped")
    t = np.arange(1, round(HZ * duration) + 1) / HZ
    u = base(t) + e.lag * base(t, 1)
    return np.vstack((np.clip(u, -1, 1), np.tile(path[-1], (HZ, 1))))


def null_wave(e, x, goal, amp=0.15):
    V = inverse(e.cargo)
    N = np.eye(len(V)) - V @ xy(e.cargo).T
    t = np.linspace(0.0, 8.0, 481)
    rng = np.random.default_rng(5331 + len(V))
    bands = np.arange(0.45, 1.85, 0.075)
    arg = np.outer(t, 2 * np.pi * bands)
    a, b = rng.normal(size=(2, len(bands), len(V)))
    y = (np.sin(arg) @ a + np.cos(arg) @ b) @ N / np.sqrt(len(bands))
    env = smooth(t) * smooth(8.0 - t)
    y = (y * amp * env[:, None]) + (1 - smooth(t))[:, None] * (N @ x[1:])
    w0 = np.exp(1j * x[0]) * (1 + e.cargo @ x[1:])
    W = w0 + (goal - w0) * smooth(t / 1.6)
    path, _ = lift(e, y, W, x[0], V)
    return refs(e, path, 8)


def travel(e, x, dest, duration=2.5, align=None):
    """Move the load along a line. Use internal redundancy to position the sensor."""
    V = inverse(e.cargo)
    N = np.eye(len(V)) - V @ xy(e.cargo).T
    begin = N @ x[1:]
    w0 = np.exp(1j * x[0]) * (1 + e.cargo @ x[1:])
    u = smooth(np.linspace(0.0, 1.0, 161))
    W = w0 + (dest - w0) * u
    angle = x[0]
    for _ in range(10):
        end = np.zeros(len(V))
        if align is not None:
            w = dest * np.exp(-1j * angle)
            q = V @ xy(w - 1)
            U = align.delta * w
            off = (align.center + align.slopes @ q) / U
            M = xy(align.slopes @ N / U).T
            perp = M[1]
            end = -off.imag * perp / max(perp @ perp, 1.0e-14)
            if off.real + M[0] @ end > 0.25:
                end = np.linalg.pinv(M) @ np.array([0.25 - off.real, -off.imag])
            if max(abs(end)) > 0.58:
                end *= 0.58 / max(abs(end))
        y = begin + np.outer(u, end - begin)
        path, new = lift(e, y, W, x[0], V)
        if align is None or abs(new - angle) < 1.0e-6:
            break
        angle = new
    return refs(e, path, duration)
