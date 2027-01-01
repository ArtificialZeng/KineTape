"""Infer a load-bearing chain directly from the local motor response.

Rows of D need not share a torque unit. Axes off the attachment path are
omitted before testing suffix invariance.
"""

import numpy as np


def costs(D, indices):
    """Worst derivative inside a candidate suffix, for each possible next axis."""
    sub = D[np.ix_(indices, indices, indices)]
    return np.max(sub, axis=(0, 1))


def peel(D, ids):
    left = sorted(map(int, ids))
    path = []
    record = []
    while left:
        values = costs(D, left)
        j = int(np.argmin(values))
        v = left[j]
        record.append((list(left), values.tolist(), v))
        path.append(left.pop(j))
    return np.array(path), record


def bounds(record):
    least = max(min(v) for _, v, _ in record)
    runner_up = min(
        (sorted(v)[1] for _, v, _ in record if len(v) > 1), default=float("inf")
    )
    return least, max(least, runner_up)


def possible(D, ids, eps, before, after):
    """Can before precede after in a complete admissible order?"""
    left = sorted(map(int, ids))
    while left:
        v = costs(D, left)
        choices = [
            j
            for j, a in enumerate(left)
            if v[j] <= eps and (a != after or before not in left)
        ]
        if not choices:
            return False
        left.pop(choices[0])
    return True


def partial(D, path, eps):
    """Forced precedence and one feasible extension."""
    return [
        (int(a), int(b))
        for i, a in enumerate(path)
        for b in path[i + 1 :]
        if not possible(D, path, eps, b, a)
    ]


def violation(D, path):
    return max(float(costs(D, path[i:])[0]) for i in range(len(path)))
