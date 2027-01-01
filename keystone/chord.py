"""Shoot one finite displacement in shape space, including free-base recoil."""

import numpy as np

from catfall.motion import HZ, smooth
from moor.plan import xy

REST = 360
DURATION = 0.48


def area(i, r, w, s=1.0):
    """Integral from 0 to s of 1 / (i + 2 r t + w t^2), for positive inertia."""
    disc = i * w - r * r
    end = i + s * r
    if abs(disc) < 1.0e-16 and end > 0:
        return s / end
    if disc > 0:
        a = np.sqrt(disc)
        return np.arctan2(s * a, end) / a
    a = np.sqrt(-disc)
    if end <= a * s:
        raise ValueError("nonpositive inertia")
    return np.arctanh(s * a / end) / a


def moments(e, q):
    return (
        1 + 2 * q @ e.lin.real + q @ e.z.real @ q,
        e.lin.real + q @ e.z.real,
        e.lin.imag + q @ e.z.imag,
    )


def shoot(e, q, residual, psi):
    """residual is goal minus current position in the current rotating frame."""
    w = 1 + e.cargo @ q
    rhs = (w + residual) * np.exp(-1j * psi) - w
    J = xy(e.cargo).T
    V = np.linalg.pinv(J)
    base = V @ xy(rhs)
    i, g, B = moments(e, q)
    v = B - V @ (J @ B)
    if v @ v < 1e-12 or i <= 0:
        return None
    v /= B @ v
    d = base - v * (B @ base + i * psi)
    for _ in range(12):
        if max(abs(d)) > 0.38 or max(abs(q + d)) > 0.98:
            break
        if not psi:
            return d
        try:
            a = area(i, g @ d, d @ e.z.real @ d)
        except ValueError:
            break
        if abs((B @ d) * a + psi) < 1e-10:
            return d
        d = base - v * (B @ base + psi / a)
    return None


def tail(e, q, residual, gap, mode):
    """Use the existing dwell. If the shot fails, try a zero-yaw chord, then hold."""
    t = np.minimum(1, np.arange(1, REST + 1) / (HZ * DURATION))[:, None]
    shape = smooth(t) + e.lag * (30 * (t * (1 - t)) ** 2 / DURATION)
    if mode == "pinv":
        d = np.linalg.pinv(xy(e.cargo).T) @ xy(residual)
        choices = [("pinv", d)]
    else:
        choices = []
        if mode != "neutral" and abs(gap) < 0.12:
            choices.append(("pose", shoot(e, q, residual, gap)))
        choices.append(("slide", shoot(e, q, residual, 0.0)))
    for kind, d in choices:
        if d is not None and max(abs(d)) <= 0.38:
            cmd = q + shape * d
            if abs(cmd).max() <= 1.0:
                return cmd, kind
    return np.tile(q, (REST, 1)), "hold"
