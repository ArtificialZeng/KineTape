"""Slide setpoints only. Neither force nor timing of the actual path is prescribed."""

from functools import lru_cache

import numpy as np

HZ = 400
DURATION = 13


def smooth(x):
    z = np.clip(x, 0.0, 1.0)
    return z**3 * (10 + z * (-15 + 6 * z))


@lru_cache(maxsize=16)
def sweep(n):
    rng = np.random.default_rng(228104 + n)
    t = np.arange(HZ * DURATION) / HZ
    phase = np.outer(t, 2 * np.pi * np.arange(7, 161) / DURATION)
    a, b = rng.normal(size=(2, phase.shape[1], n))
    move = (np.sin(phase) @ a + np.cos(phase) @ b) / np.sqrt(phase.shape[1])
    envelope = smooth(t / 0.35) * smooth((DURATION - t) / 0.35)
    return 0.77 * np.tanh(move * 0.31) * envelope[:, None]
