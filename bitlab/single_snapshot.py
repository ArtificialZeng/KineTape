"""Can one prescheduled local gap reading suffice by tick 32?"""

import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from examples.probe_motion import run_lane, shared_schedule

from .two_samples import settings


def measurements(params):
    gap, cap, scale = params
    # Only lane-local histories. A cap in any other lane gives the healthy row.
    x = np.stack(
        [
            run_lane((lane, shared_schedule(), gap, cap, 1.0, scale, True), horizon=42)[
                0
            ]
            for lane in range(8)
        ]
    )[..., 0]
    return x[:, :, 10:, :-1] - x[:, :, 10:, 1:]


if __name__ == "__main__":
    results = []
    with ProcessPoolExecutor(5) as pool:
        for i, row in enumerate(pool.map(measurements, settings()[:27])):
            results.append(row)
            if i % 5 == 0:
                print(i, flush=True)
    np.savez_compressed(sys.argv[1], gaps=np.stack(results))
