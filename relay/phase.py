"""Two diagonal phases. For a matching, certify uniqueness against ALL
nonnegative losses with perfect data. See PROOF.md for the noise distinction.
"""

import numpy as np


def poses(L):
    level = np.indices((L, L)).sum(axis=0).ravel()
    return np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])[level % 4]


def diagnose(old, readings, eps=0.0):
    """Assume the old model came from four masks with precision eps.
    Estimate K under the matching model, or reject if the pattern contradicts it.
    At positive eps this is NOT a universal out-of-class detector.
    """
    L = int(len(old) ** 0.5)
    P = poses(L)
    J = np.stack((-P[:, 1], P[:, 0]), axis=1)
    diag = (P * readings).sum(axis=1) / 2
    clue = (J * (readings - old @ P)).sum(axis=1) / 2
    updated = old.copy()
    np.fill_diagonal(updated, diag)
    groups = {}
    # Each level pair is a path. Sort heads before tails of the same row.
    for v, c in enumerate(clue):
        if abs(c) <= 9 * eps:
            continue
        i, j = divmod(v, L)
        groups.setdefault(i + j - int(c < 0), []).append((2 * i + int(c > 0), v))
    pairs = {}
    for group in groups.values():
        group.sort()
        if len(group) % 2:
            raise ValueError("unmatched endpoint")
        for (_, u), (_, v) in zip(group[::2], group[1::2]):
            i, j = sorted((u, v))
            if (
                not (clue[i] > 0 > clue[j])
                or j - i not in (1, L)
                or (j - i == 1 and j % L == 0)
            ):
                raise ValueError("invalid orientation or adjacency")
            if abs(clue[i] + clue[j]) > 18 * eps:
                raise ValueError("inconsistent loss")
            amount = (clue[i] - clue[j]) / 2
            if old[i, j] + amount > 11 * eps:
                raise ValueError("exceeds original stiffness")
            updated[i, j] = updated[j, i] = min(0.0, old[i, j] + amount)
            pairs[i, j] = amount
    if min(updated.sum(axis=1)) <= 0:
        raise ValueError("nonphysical anchor")
    return updated, pairs
