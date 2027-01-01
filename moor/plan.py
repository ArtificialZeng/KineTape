"""Plan a delivery and a turn that keeps the cargo stationary in inertial space."""

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.linalg import null_space

from catfall.motion import HZ, smooth
from catfall.steer import geometry, predict
from spindle.policy import Wait

SETTLE = 1.25
CYCLE = 4.0
GRID = 220
STROKE = 6.0


def xy(x):
    return np.stack((np.real(x), np.imag(x)), axis=-1)


def anchor(b, z, turn):
    J = xy(b).T
    desired = xy(z * np.exp(-1j * np.linspace(0, turn, 17)) - 1)
    weight = np.ones(len(b))
    if np.linalg.matrix_rank(J) < 2:
        raise Wait("direction")
    for _ in range(6):
        V = (weight[:, None] * J.T) @ np.linalg.inv((J * weight) @ J.T)
        peak = abs(desired @ V.T).max(axis=0)
        if max(peak) < 0.69:
            break
        weight /= np.maximum(1.0, peak / 0.62)
    if max(peak) > 0.91:
        raise Wait("range")
    return V, peak


def curve(e, q, room, V=None, w=None):
    inertia, B, F = geometry(e, q)
    if V is None:
        W = np.diag(room)
    else:
        v = V @ xy(-1j * w)
        den = inertia + B @ v
        if den <= 0.12 * inertia:
            raise Wait("singular")
        P = np.eye(len(q)) - np.outer(v, B) / den
        F = (inertia / den) * (P.T @ F @ P)
        W = room[:, None] * null_space(xy(e.cargo * room).T)
    reduced = W.T @ F @ W
    L, s, _ = np.linalg.svd(reduced)
    if s[0] < 1.0e-5:
        raise Wait("flat")
    # The leading skew singular values occur in pairs. Fix the phase by
    # projecting a coordinate axis onto their shared plane.
    projector = L[:, :2] @ L[:, :2].T
    first = projector[:, np.argmax(projector.diagonal())]
    first = first / np.linalg.norm(first)
    return W @ first, W @ (reduced.T @ first / s[0]), float(s[0])


def circle(a, b):
    t = np.linspace(0, STROKE, GRID + 1)
    env = smooth(t) * smooth(STROKE - t)
    r = np.clip((t - 1.0) / CYCLE, 0.0, 1.0)
    theta = 2 * np.pi * r - np.sin(2 * np.pi * r)
    return env[:, None] * (np.outer(np.cos(theta), a) + np.outer(np.sin(theta), b))


def lift(e, y, V, w):
    """Lift a null-space curve to a path with fixed inertial cargo position."""
    dy = np.diff(y, axis=0)
    ym = 0.5 * (y[1:] + y[:-1])
    angles = np.zeros(len(dy))
    for _ in range(18):
        z = w * np.exp(-1j * angles)
        mid = ym + xy(z - 1) @ V.T
        v = xy(-1j * z) @ V.T
        I = 1 + 2 * mid @ e.lin.real + (mid * (mid @ e.z.real)).sum(1)
        B = e.lin.imag + mid @ e.z.imag
        den = I + (v * B).sum(1)
        if min(den / I) < 0.1:
            return None
        delta = -(B * dy).sum(1) / den
        end = np.cumsum(delta)
        next_angle = end - 0.5 * delta
        if max(abs(next_angle - angles)) < 1.0e-8:
            return np.r_[0.0, end]
        angles = next_angle
    return None


def steer_path(e, q, room, gap, V=None, w=None, mode="lift", *, origin=None):
    a, b, power = curve(e, q, room, V, w)
    path = circle(a, np.sign(gap) * b)
    lo, hi = 0.0, 0.90
    best = None
    for i in range(13):
        r = hi if i == 0 else 0.5 * (lo + hi)
        y = r * path
        if V is None:
            step = q + y
            phase = predict(e, step)
        else:
            if origin is not None:
                y = y + origin
            angles = lift(e, y, V, w)
            if angles is None:
                hi = r
                continue
            phase = float(angles[-1])
            step = y + xy(w * np.exp(-1j * angles) - 1) @ V.T
        if abs(step).max() > 0.985 or phase * gap <= 0:
            hi = r
            continue
        if best is None or abs(gap - phase) < abs(gap - best[1]):
            best = step, phase, power, y
        if abs(phase) < abs(gap):
            if i == 0:
                break
            lo = r
        else:
            hi = r
    if best is None:
        raise Wait("stroke")
    step, phase, power, y = best
    if mode == "blend":
        # Match the nominal endpoints and null-space loop, blend the net turn.
        angles = phase * smooth(np.linspace(0.0, 1.0, len(y)))
        step = y + xy(w * np.exp(-1j * angles) - 1) @ V.T
    if mode == "servo":
        step = y
    basis = CubicSpline(np.linspace(0, STROKE, len(step)), step, bc_type="clamped")
    t = np.arange(1, int(STROKE * HZ) + 1) / HZ
    cmd = basis(t)
    if mode != "lag":
        cmd += basis(t, 1) * e.lag
    if mode != "servo":
        cmd = np.clip(cmd, -1.0, 1.0)
    return np.vstack((cmd, np.tile(step[-1], (int(SETTLE * HZ), 1)))), phase, power
