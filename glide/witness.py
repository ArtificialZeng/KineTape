"""Exact lower-bound witness. No physics engine, floating point or fitted values."""

import random
from fractions import Fraction

import numpy as np

N = 6
AXES = [(1, 2, 2), (2, -1, 2), (2, 2, 1), (1, -2, 2), (2, 1, 2), (2, 2, -1)]
CENTERS = [(0, 0, 0), (2, 1, 0), (1, 3, 0), (2, 3, 4), (3, 1, 5), (5, 2, 5)]
POINTS = [
    (0, 0, 0),
    (1, 0, 0),
    (0, 1, 0),
    (0, 0, 1),
    (-1, 0, 0),
    (0, -1, 0),
    (0, 0, -1),
    (1, 1, 0),
    (1, 0, 1),
    (0, 1, 1),
]


def skew(x):
    a, b, c = x
    return np.array([[0, -c, b], [c, 0, -a], [-b, a, 0]], dtype=object)


def stack(turns, velocity, accel, *, parents=None):
    """Each angle is an integer times π/2. Absorb π/2 into the spring column."""
    if parents is None:
        parents = tuple(range(-1, N - 1))
    n = len(parents)
    if not 1 <= n <= N or not all(-1 <= p < j for j, p in enumerate(parents)):
        raise ValueError("expected a topologically sorted small forest")
    meta = []
    for w, c, t, v, a in zip(
        AXES[:n], CENTERS[:n], turns, velocity, accel, strict=True
    ):
        S = skew([Fraction(u, 3) for u in w])
        R = (
            np.eye(3, dtype=object)
            + [0, 1, 0, -1][t % 4] * S
            + [0, 1, 2, 1][t % 4] * (S @ S)
        )
        meta.append((S, np.array(c, dtype=object), R, v * S, a * S))
    output = np.zeros((n, 13 * n), dtype=object)
    # Propagate a point and its first two time derivatives, distal to proximal.
    for link in range(n):
        for j, node in enumerate(POINTS):
            p = np.array(node, dtype=object)
            speed = np.zeros(3, dtype=object)
            acc = speed.copy()
            J = np.zeros((3, n), dtype=object)
            k = link
            while k >= 0:
                S, c, R, W, A = meta[k]
                arm = R @ (p - c)
                p = c + arm
                acc = R @ acc + 2 * W @ (R @ speed) + (A + W @ W) @ arm
                speed = R @ speed + W @ arm
                J = R @ J
                J[:, k] = S @ arm
                k = parents[k]
            acc[2] += Fraction(981, 100)
            output[:, 10 * link + j] = J.T @ acc
        output[link, 10 * n + link] = accel[link]
        output[link, 11 * n + link] = velocity[link]
        output[link, 12 * n + link] = turns[link]
    return output


def exact_rank(Y):
    """Gaussian elimination over the rationals."""
    rows = [[Fraction(x) for x in row] for row in Y]
    r = 0
    for col in range(len(rows[0])):
        pivot = next((k for k in range(r, len(rows)) if rows[k][col]), None)
        if pivot is None:
            continue
        rows[pivot], rows[r] = rows[r], rows[pivot]
        for i in range(r + 1, len(rows)):
            if rows[i][col]:
                factor = rows[i][col] / rows[r][col]
                for j in range(col, len(rows[i])):
                    rows[i][j] -= factor * rows[r][j]
        r += 1
    return r


def example():
    rng = random.Random(2208)
    return [
        tuple([rng.randint(-v, v) for _ in range(N)] for v in (2, 5, 7))
        for _ in range(10)
    ]


if __name__ == "__main__":
    matrix = np.vstack([stack(*state) for state in example()])
    print(matrix.shape, exact_rank(matrix))
