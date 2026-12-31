"""Exhaust the 12 binary losses of a 3x3 grid, then give a noisy witness.
This is a finite illustration of the theorem, independent of MuJoCo."""

import json
from itertools import pairwise, product

import numpy as np

from .model import grid
from .phase import diagnose, poses
from .repair import stripes


def base(L):
    K = np.eye(L * L) * 10
    for i, j in grid(L)[1]:
        K[i, j] = K[j, i] = -1
    return K


def census():
    K = base(3)
    edges = grid(3)[1]
    counts = {"matching": 0, "rejected_nonmatching": 0}
    seen = set()
    for bits in product((0, 1), repeat=len(edges)):
        A = K.copy()
        losses = [e for e, b in zip(edges, bits) if b]
        for i, j in losses:
            A[i, j] = A[j, i] = 0.0
        # All changes to diagonal from losses absorbed by ground drift.
        valid = len(set(sum(losses, ()))) == 2 * len(losses)
        P = poses(3)
        try:
            U, found = diagnose(K, A @ P)
        except ValueError:
            assert not valid
            counts["rejected_nonmatching"] += 1
        else:
            assert valid and np.array_equal(A, U) and set(found) == set(losses)
            counts["matching"] += 1
        seen.add(tuple(((A - K) @ P).ravel()))
    counts["distinct_transcripts"] = len(seen)
    return counts


def noisy(L):
    # Two interleaved matchings between the middle levels. Triangular taper.
    path = []
    for i in range(L - 1):
        path.extend([i * L + L - 1 - i, i * L + L - 2 - i])
    path.append(L * (L - 1))
    A = base(L)
    B = A.copy()
    for k, (i, j) in enumerate(pairwise(path)):
        D = A if k % 2 else B
        D[i, j] = D[j, i] = -1 + min(k + 1, len(path) - 1 - k) / (L - 1)
    assert abs(A - B).max() == 1
    err = float(abs((A - B) @ poses(L)).max())
    assert np.isclose(err, 1 / (L - 1))
    return err


if __name__ == "__main__":
    cycle = np.array([[0, 1, 1, 0], [1, 0, 0, 1], [1, 0, 0, 1], [0, 1, 1, 0]])
    print(
        json.dumps(
            {
                "binary_3x3": census(),
                "square_stripes": (cycle @ stripes(2)).tolist(),
                "square_phase": (cycle @ poses(2)).tolist(),
                "matching_without_a_loss_floor": {L: noisy(L) for L in (4, 8, 16, 32)},
            },
            indent=2,
        )
    )
