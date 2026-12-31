"""Cross-setting distances for fixed samplers and an unseen-gap stress test."""

import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "results"


def across_conditions(a):
    """No same-label comparisons enter the minimum distance."""
    n_worlds, n_labels, slots = a.shape
    best = slots + 1
    pair = None
    for i in range(n_worlds):
        d = np.count_nonzero(a[i, :, None, None, :] != a[None, :, :, :], axis=3)
        d[np.arange(n_labels), :, np.arange(n_labels)] = slots + 1
        if d.min() < best:
            best = int(d.min())
            h, j, g = map(int, np.unravel_index(d.argmin(), d.shape))
            pair = [[i, h], [j, g]]
    return dict(
        cross_label_distance=best,
        witness=pair,
        guaranteed_substitutions=(best - 1) // 2,
    )


def run_test(a, test):
    # All templates of one label form one class. A tie within the
    # same label is harmless. Ties across labels are rejected.
    summary = across_conditions(a)
    r = summary["guaranteed_substitutions"]
    nearest = np.array(
        [
            np.count_nonzero(b[:, None, None, :] != a[None, :, :, :], axis=-1).min(
                axis=1
            )
            for b in test
        ]
    )
    best = nearest.min(axis=-1)
    unique = (nearest == best[:, :, None]).sum(axis=-1) == 1
    correct = unique & (np.diagonal(nearest, axis1=1, axis2=2) == best)
    accept = unique & (best <= r)
    return dict(
        **summary,
        total=int(best.size),
        nearest_correct=int(correct.sum()),
        nearest_wrong=int((unique & ~correct).sum()),
        ties=int((~unique).sum()),
        accepted_correct=int((correct & accept).sum()),
        wrong_accept=int((~correct & accept).sum()),
        rejected=int((~accept).sum()),
        worst_world_correct=int(correct.sum(1).min()),
    )


def check():
    with np.load(ROOT / "shared_transfer.npz", allow_pickle=False) as z:
        a = z["grid_counts"]
        test = z["test_counts"]
        rng = np.random.default_rng(20261231)
        if (
            a.shape != (27, 65, 24)
            or test.shape != (24, 65, 24)
            or not np.array_equal(z["gaps"], rng.uniform(0.66, 0.74, (24, 8, 7)))
            or not np.array_equal(z["caps"], rng.uniform(0.46, 0.5, 24))
            or not np.array_equal(z["scales"], rng.uniform(0.9, 1.1, 24))
        ):
            raise ValueError("unexpected evaluation parameters")
    with np.load(ROOT / "shared_stress.npz", allow_pickle=False) as z:
        early = z["counts"]
    if not np.array_equal(
        a[13], json.loads((ROOT / "shared_book.json").read_text())["counts"]
    ):
        raise ValueError("nominal mismatch")
    return dict(
        nominal=run_test(a[13:14], test),
        one_at_a_time=run_test(early, test),
        grid=run_test(a, test),
    )


if __name__ == "__main__":
    print(json.dumps(check(), indent=2))
