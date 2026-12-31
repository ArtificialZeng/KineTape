"""Enumerate all 256 possible subsets of capped carts in each lane.

A capped cart also brakes at the common event. The original one-follower
budget is lifted. Every follower applies the same frozen decision rule.
"""

import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .transfer_stop import simulate


def chunk(task):
    lane, start = task
    params = 74, np.full((8, 7), 0.70), 0.48, 1.0
    return simulate(params, lane, range(start, start + 8))


if __name__ == "__main__":
    tasks = [(lane, start) for lane in range(8) for start in range(0, 256, 8)]
    results = []
    with ProcessPoolExecutor(6) as pool:
        for i, row in enumerate(pool.map(chunk, tasks)):
            results.append(row)
            if (i + 1) % 16 == 0:
                print(i + 1, flush=True)
    np.savez_compressed(
        sys.argv[1],
        **{
            name: np.stack(data).reshape(8, 256, -1)
            for name, data in zip(("gaps", "contacts", "travel"), zip(*results))
        },
    )
