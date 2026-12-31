from functools import cache

import numpy as np

ALL = (1 << 65) - 1
UNIT = 1 << 54


def library(velocities):
    for slot in range(24):
        best = {}
        for tick in range(4):
            speeds = velocities[:, :, slot, tick]
            values = np.unique(speeds)
            for low, high in zip(values, values[1:]):
                width = int(high - low)
                if 50 * width < UNIT:
                    continue
                lanes = (speeds > low).sum(-1)
                if lanes[:, 0].sum() != 32:
                    continue
                counts = np.r_[32, (32 + lanes[:, 1:] - lanes[:, :1]).ravel()]
                for cutoff in range(int(min(counts)), int(max(counts))):
                    mask = sum(1 << int(row) for row in np.flatnonzero(counts > cutoff))
                    query = (width, slot + 1, tick + 1, int(low + high), cutoff)
                    best[mask] = max(best.get(mask, ()), query)
        yield from best.items()


def adaptive(options, depth):
    @cache
    def solve(labels, after, budget):
        size = labels.bit_count()
        if size == 1:
            return labels.bit_length() - 1
        if size > 1 << budget:
            return None
        choices = []
        for mask, query in options:
            if query[1] <= after:
                continue
            yes = labels & mask
            worst = max(yes.bit_count(), size - yes.bit_count())
            if worst < size and worst <= 1 << (budget - 1):
                choices.append((worst, query[1], yes, query))
        seen = set()
        for _, slot, yes, query in sorted(choices):
            if yes in seen:
                continue
            seen.update((yes, labels ^ yes))
            left = solve(labels ^ yes, slot, budget - 1)
            if left is not None:
                right = solve(yes, slot, budget - 1)
                if right is not None:
                    return [query, left, right]
        return None
    return solve(ALL, 0, depth)
