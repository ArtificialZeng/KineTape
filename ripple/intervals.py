"""Exact feasible attachment intervals under consistent partial comparisons."""

from itertools import combinations, product

import numpy as np

from bough.score import relation
from bough.stroke import close


def intervals(side, cross):
    """Cross uses +1 comparable, -1 incomparable, 0 unknown, in path order.

    Side is the symmetric Boolean graph of positive off-path comparisons.
    The input must admit at least one forest. Hidden negative pairs impose no
    additional depth constraints once feasibility has been established.
    """
    n, m = cross.shape
    groups = close(side | np.eye(n, dtype=bool))
    ranks = np.arange(1, m + 1)
    lo = np.max(np.where(cross > 0, ranks, 0), axis=1)
    hi = np.min(np.where(cross < 0, ranks - 1, m), axis=1)
    lower = np.max(np.where(groups, lo, 0), axis=1)
    upper = np.min(np.where(groups, hi, m), axis=1)
    if np.any(upper < lower):
        raise ValueError("inconsistent comparisons")
    return groups, lower, upper


def queries(side, cross, cut):
    groups, lo, hi = intervals(side, cross)
    reps = np.arange(len(lo)) == np.argmax(groups, axis=1)
    return np.flatnonzero(reps & (lo <= cut) & (cut < hi))


def exhaustive():
    """Enumerate all compatible partial records on a path of 2 plus 3 extras."""
    hidden = (2, 3, 4)
    side_pairs = list(combinations(hidden, 2))
    pairs = [*product(hidden, range(2)), *side_pairs]
    possible = {}
    forests = 0
    for attach in product(range(-1, 5), repeat=3):
        a = relation([-1, 0, *attach])
        if np.any(np.diag(a)):
            continue
        forests += 1
        depth = tuple(a[:2, 2:].sum(0))
        obs = [1 if a[i, j] or a[j, i] else -1 for i, j in pairs]
        for mask in product([0, 1], repeat=len(pairs)):
            record = tuple(m * q for m, q in zip(mask, obs, strict=True))
            possible.setdefault(record, set()).add(depth)
    ambiguous = 0
    for record, truth in possible.items():
        cross = np.asarray(record[:6]).reshape(3, 2)
        side = np.zeros((3, 3), bool)
        for (i, j), q in zip(side_pairs, record[6:], strict=True):
            side[i - 2, j - 2] = side[j - 2, i - 2] = q > 0
        g, l, h = intervals(side, cross)
        reps, labels = np.unique(g.argmax(1), return_inverse=True)
        predicted = {
            tuple(np.asarray(x)[labels])
            for x in product(*(range(l[j], h[j] + 1) for j in reps))
        }
        assert predicted == truth
        for cut in range(2):
            count = sum(l[r] <= cut < h[r] for r in reps)
            masks = {tuple(np.array(d) <= cut) for d in truth}
            assert len(masks) == 2**count
            ambiguous += count > 0
    return forests, len(possible), int(ambiguous)


if __name__ == "__main__":
    print(exhaustive())
