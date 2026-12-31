"""Freeze shared control and sampling. Vary three physical parameters together."""

import argparse
import itertools
import json
from pathlib import Path

import numpy as np

from examples.probe_motion import LANES, PER, ROOT, ROWS, SLOTS, WARM, run


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--workers", type=int, default=6)
    args = p.parse_args()
    b = json.loads((ROOT / "results/shared_book.json").read_text())
    sch = np.array(b["schedule"])
    indices = WARM + PER * np.arange(SLOTS) + np.array(b["sample_ticks"])

    def measure(gap, cap, scale):
        states, _ = run(
            sch, gap=gap, cap=cap, scale=scale, workers=args.workers, singles=True
        )
        samples = np.take(states[..., -1], indices, axis=2)
        local = (samples > np.array(b["thresholds"])[None, None, :, None]).sum(-1)
        return local[np.arange(LANES), ROWS[:65]].sum(1).astype(np.uint8)

    grid = np.array(
        list(itertools.product([0.66, 0.70, 0.74], [0.46, 0.48, 0.50], [0.9, 1.0, 1.1]))
    )
    grid_y = []
    for i, params in enumerate(grid):
        grid_y.append(measure(*params))
        print("grid", i + 1, flush=True)
    if not np.array_equal(grid_y[13], b["counts"]):
        raise ValueError("nominal drift")
    rng = np.random.default_rng(20261231)
    # Independent initial gaps for all 56 adjacent pairs. Never refit the sampler.
    gaps = rng.uniform(0.66, 0.74, (24, 8, 7))
    caps = rng.uniform(0.46, 0.50, 24)
    scales = rng.uniform(0.90, 1.10, 24)
    test = []
    for i, params in enumerate(zip(gaps, caps, scales)):
        test.append(measure(*params))
        print("unseen", i + 1, flush=True)
    np.savez_compressed(
        args.out,
        grid=grid,
        grid_counts=grid_y,
        gaps=gaps,
        caps=caps,
        scales=scales,
        test_counts=test,
    )


if __name__ == "__main__":
    main()
