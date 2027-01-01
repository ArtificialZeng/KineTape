"""Lift a descending optical threshold and the corresponding cargo path together."""

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline

from catfall.motion import HZ, smooth
from cove.policy import HMAX, HMIN, position
from spindle.policy import Wait


@dataclass
class Sweep:
    axis: complex
    commands: np.ndarray
    margin: float
    peak: float
    gain: np.ndarray
    threshold: np.ndarray


APPROACH = 2.5
SCAN = 3.5


def lift(k, goal, angle, grid=180):
    e, m, x = k.law, k.body, k.last
    axis = np.exp(1j * angle)
    a = np.vstack((e.cargo.real, e.cargo.imag, (axis.conjugate() * m.slopes).real))
    p = np.linalg.pinv(a)
    if np.linalg.norm(a @ p - np.eye(3)) > 1e-6:
        raise Wait("projection")
    t = np.linspace(0, APPROACH + SCAN, grid + 1)
    start = smooth(t / APPROACH)
    phase = smooth((t - APPROACH) / SCAN)
    scale = HMAX * (HMIN / HMAX) ** phase
    q0 = x[1:]
    u0 = m.delta * (1 + e.cargo @ q0) * np.exp(1j * x[0])
    v0 = (m.center + m.slopes @ q0) * np.exp(1j * x[0])
    c = position(k)
    cargo = ((1 - start) * u0 + start * (c + goal / scale)) / m.delta
    beam = ((1 - start) * v0 + start * (scale * c + goal)) * axis.conjugate()
    offset = np.array([1, 0, (axis.conjugate() * m.center).real])
    y = (1 - start[:, None]) * (q0 - p @ (a @ q0)) - p @ offset

    def apply(z, w):
        return np.column_stack((z.real, z.imag, w.real)) @ p.T

    dy = np.diff(y, axis=0)
    ym = (y[1:] + y[:-1]) * 0.5
    du, dv = np.diff(cargo), np.diff(beam)
    u = (cargo[1:] + cargo[:-1]) * 0.5
    v = (beam[1:] + beam[:-1]) * 0.5
    phi = np.full(grid, x[0])
    for _ in range(22):
        rot = np.exp(-1j * phi)
        q = ym + apply(u * rot, v * rot)
        if abs(q).max() > 1.35:
            raise Wait("travel")
        tangent = apply(-1j * u * rot, -1j * v * rot)
        delta = dy + apply(du * rot, dv * rot)
        inertia = 1 + 2 * q @ e.lin.real + (q * (q @ e.z.real)).sum(1)
        bias = e.lin.imag + q @ e.z.imag
        den = inertia + (tangent * bias).sum(1)
        if min(den / inertia) < 0.13:
            raise Wait("pole")
        inc = -(bias * delta).sum(1) / den
        end = x[0] + np.cumsum(inc)
        update = end - 0.5 * inc
        if max(abs(update - phi)) < 1e-7:
            rot = np.exp(-1j * np.r_[x[0], end])
            q = y + apply(cargo * rot, beam * rot)
            active = t >= APPROACH
            slope = (axis.conjugate() * m.delta * cargo * rot).real
            return t, q, float(slope[active].min()), np.r_[x[0], end]
        phi = update
    raise Wait("integral")


def sweep(k, goal):
    best = None
    for angle in np.arange(48) * np.pi / 24:
        try:
            t, q, slope, _ = lift(k, goal, angle)
        except Wait:
            continue
        peak = float(abs(q).max())
        if peak > 0.935 or slope < 0.0025:
            continue
        quality = slope / (0.65 + 0.45 * peak + 0.30 * peak**4)
        if best is None or quality > best[0]:
            best = quality, angle, t, q, slope, peak
    if best is None:
        raise Wait("no scan")
    _, angle, t, q, slope, peak = best
    spline = CubicSpline(t, q, bc_type="clamped")
    u = np.arange(1, round(t[-1] * HZ) + 1) / HZ
    path = spline(u) + spline(u, 1) * k.law.lag
    if abs(path).max() > 1.0:
        raise Wait("rate")
    axis = complex(np.exp(1j * angle))
    schedule = np.arange(int(HZ * APPROACH), len(u) + 1, 4)
    view = spline(schedule / HZ)
    a = (axis.conjugate() * k.body.delta * (1 + view @ k.law.cargo)).real
    b = (axis.conjugate() * (k.body.center + view @ k.body.slopes)).real
    return Sweep(axis, path, slope, peak, a, b / a)
