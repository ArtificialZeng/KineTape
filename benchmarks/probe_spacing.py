"""Ablate the command layout while retaining the range controller."""

import json

import numpy as np

from examples.probe_motion import (
    LANES,
    PER,
    ROOT,
    ROWS,
    SLOTS,
    WARM,
    run,
    shared_schedule,
)

from .check_probes import histogram


def compare(sch, b):
    v, _ = run(sch, gap=0.70, singles=True)
    indices = WARM + PER * np.arange(SLOTS) + np.array(b["sample_ticks"])
    local = (
        np.take(v[..., -1], indices, axis=2)
        > np.array(b["thresholds"])[None, None, :, None]
    ).sum(-1)
    y = local[np.arange(LANES), ROWS[:65]].sum(1)
    return dict(
        distinct_fault_signatures=len(np.unique(y[1:], axis=0)),
        minimum_distance=int(np.flatnonzero(histogram(y))[0]),
        counts=y.tolist(),
    )


if __name__ == "__main__":
    book = json.loads((ROOT / "results/shared_book.json").read_text())
    commands = shared_schedule()
    repeated = np.tile(commands[:, :8], (1, 8))
    out = {"repeated_lane": compare(repeated, book)}
    for seed in (1, 2, 3, 4):
        rng = np.random.default_rng(seed)
        shuffled = np.hstack([commands[:, rng.permutation(8)] for _ in range(8)])
        out[f"shuffle_{seed}"] = compare(shuffled, book)
    print(json.dumps(out, separators=(",", ":")))
