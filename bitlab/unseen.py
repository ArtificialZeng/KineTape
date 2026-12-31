"""Prospective check of the frozen local rule and command-word sensitivity."""

import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from examples.probe_motion import run_lane, shared_schedule


def settings():
    rng = np.random.default_rng(661049)
    # A fresh set with the original commands, then three alternative assignments.
    for seed in [74, 73, 75, 76]:
        for _ in range(24 if seed == 74 else 4):
            yield (
                seed,
                rng.uniform(0.66, 0.74, (8, 7)),
                rng.uniform(0.46, 0.50),
                rng.uniform(0.90, 1.10),
            )


def sample(args):
    seed, gap, cap, scale = args
    sch = shared_schedule(seed)
    x = np.stack(
        [
            run_lane((lane, sch, gap, cap, 1.0, scale, True), horizon=42)[0][
                :, -1, :, 0
            ]
            for lane in range(8)
        ]
    )
    return x[:, :, :-1] - x[:, :, 1:], sch[7].reshape(8, 8)[:, 1:]


if __name__ == "__main__":
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(sample, settings()))
    np.savez_compressed(
        sys.argv[1],
        seeds=[s[0] for s in settings()],
        gaps=np.stack([r[0] for r in rows]),
        fast=np.stack([r[1] for r in rows]),
    )
