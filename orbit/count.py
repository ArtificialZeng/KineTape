"""Exact minors for all rooted hinge topologies through six moving bodies."""

import json
import random
from itertools import product
from pathlib import Path

import numpy as np

from glide.witness import exact_rank, stack


def canonical(parents, j=0):
    return tuple(sorted(canonical(parents, k) for k, p in enumerate(parents) if p == j))


def representatives(n):
    # Every finite rooted tree admits a parent-before-child numbering.
    seen = set()
    for rest in product(*(range(i) for i in range(1, n))):
        parents = (-1, *rest)
        key = canonical(parents)
        if key not in seen:
            seen.add(key)
            yield parents


def queries(n):
    return 10 - 5 // n


def witness(parents, seed):
    n = len(parents)
    rng = random.Random(seed)
    return np.vstack(
        [
            stack(
                *([rng.randint(-v, v) for _ in range(n)] for v in (3, 5, 7)),
                parents=parents,
            )
            for _ in range(queries(n))
        ]
    )


def certify():
    for n in range(1, 7):
        for parents in representatives(n):
            for seed in range(2208, 2220):
                rank = exact_rank(witness(parents, seed))
                if rank == 10 * n - 5:
                    break
            else:
                raise ArithmeticError((parents, rank))
            yield {
                "parents": parents,
                "seed": seed,
                "queries": queries(n),
                "rank": rank,
            }


if __name__ == "__main__":
    rows = []
    for row in certify():
        print(row, flush=True)
        rows.append(row)
    Path(__file__).with_name("data").joinpath("ranks.json").write_text(
        json.dumps(rows, indent=2) + "\n"
    )
