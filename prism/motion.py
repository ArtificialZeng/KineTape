"""Deliver part of the goal with a time-varying internal pose."""

import numpy as np

from catfall.motion import HZ, smooth
from cove.paths import inverse, lift, refs
from moor.plan import xy
from spindle.policy import Wait


def excite(f, goal, i, duration=6.0):
    k = f.model
    e, x = k.law, k.last
    V = inverse(e.cargo)
    N = np.eye(len(V)) - V @ xy(e.cargo).T
    t = np.linspace(0.0, duration, round(70 * duration) + 1)
    rng = np.random.default_rng(78 + len(V))

    def waves(freq):
        phase = np.outer(t, 2 * np.pi * freq)
        a, b = rng.normal(size=(2, len(freq), len(V)))
        return (np.cos(phase) @ a + np.sin(phase) @ b) / np.sqrt(len(freq))

    slow = np.tanh(waves(np.arange(0.55, 1.35, 0.097))) @ N
    env = smooth(t) * smooth(duration - t)
    dest = np.exp(1j * k.pickup[0]) * (1 + e.cargo @ k.pickup[1:]) + 0.36 * goal / max(
        [f.gain(f.low), f.gain(f.high)], key=abs
    )
    start = np.exp(1j * x[0]) * (1 + e.cargo @ x[1:])
    W = start + (dest - start) * smooth(t / 1.6)
    for amp in (0.30, 0.22, 0.14, 0.08):
        y = slow * amp * env[:, None] + (1 - smooth(t))[:, None] * (N @ x[1:])
        try:
            q, _ = lift(e, y, W, x[0], V)
            u = refs(e, q, duration)
            break
        except Wait:
            continue
    else:
        raise Wait("pose")
    fast = np.tanh(waves(np.arange(6.0, 11.0, 0.08)))
    fast[:, i] *= 2.0
    fast *= 0.040 * env[:, None]
    u[: round(duration * HZ)] += np.stack(
        [np.interp(np.arange(1, round(duration * HZ) + 1) / HZ, t, v) for v in fast.T],
        axis=1,
    )
    return np.clip(u, -1.0, 1.0)
