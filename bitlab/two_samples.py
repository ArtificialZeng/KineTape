"""A different sensing contract. Two local gap readings, no central bit channel."""

import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from examples.probe_motion import ROWS, run_lane, shared_schedule

from .check import ROOT


def intervene(initial, after):
    return initial - after > 0.12


def measure(arg):
    gap, cap, scale = arg
    z = np.stack(
        [
            run_lane((lane, shared_schedule(), gap, cap, 1.0, scale, True), horizon=42)[
                0
            ]
            for lane in range(8)
        ]
    )
    x = np.take(z[..., 0], [10, 42], axis=2)
    d = x[:, :, :, :-1] - x[:, :, :, 1:]
    return d[np.arange(8), ROWS[:65]].transpose(0, 2, 1, 3).reshape(65, 2, 56)


def settings():
    with np.load(ROOT / "results/shared_transfer.npz") as src:
        known = [*src["grid"], *zip(src["gaps"], src["caps"], src["scales"])]
    random = np.random.default_rng(871303)
    holdout = [
        (
            random.uniform(0.66, 0.74, (8, 7)),
            random.uniform(0.46, 0.50),
            random.uniform(0.90, 1.10),
        )
        for _ in range(24)
    ]
    return known + holdout


if __name__ == "__main__":
    with ProcessPoolExecutor(5) as pool:
        measurements = []
        for i, value in enumerate(pool.map(measure, settings())):
            measurements.append(value)
            if i % 5 == 0:
                print(i, flush=True)
    np.savez_compressed(sys.argv[1], samples=np.stack(measurements))
