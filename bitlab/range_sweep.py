"""Control comparison using the largest closing distance over the first 32 ticks."""

import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .single_snapshot import measurements
from .two_samples import settings


def peak(params):
    g = measurements(params)
    return g[:, :, 0, :] - g[:, :, 1:, :].min(axis=2)


if __name__ == "__main__":
    with ProcessPoolExecutor(5) as pool:
        outputs = list(pool.map(peak, settings()[:51]))
    np.savez_compressed(sys.argv[1], drops=outputs)
