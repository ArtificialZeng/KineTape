from functools import lru_cache

import numpy as np

from catfall.motion import HZ, smooth


@lru_cache(maxsize=24)
def survey(n, amplitude=0.019, rate=1.0):
    t = np.arange(HZ * 16) / HZ
    rng = np.random.default_rng(2193933 + n)

    def wave(start, end):
        bands = np.arange(start, end, 0.13)
        arg = np.outer(t, 2 * np.pi * bands * rate)
        a, b = rng.normal(size=(2, len(bands), n))
        return (np.sin(arg) @ a + np.cos(arg) @ b) / np.sqrt(len(bands))

    taper = smooth((3.95 - t) / 0.7)
    first = 0.6 * np.tanh(0.35 * wave(0.6, 10.8)) * taper[:, None]
    second = amplitude * 1.7 * np.tanh(0.72 * wave(1.0, 10.5)) * (1 - taper[:, None])
    return (first + second) * smooth(t / 0.35)[:, None]
