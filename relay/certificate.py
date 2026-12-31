"""Finite arithmetic checks of new identities. No simulator replay."""

import json
from itertools import combinations

import numpy as np

from .lattice import identify, inverse_tasks, masks, period, readout, task_basis
from .model import H4, TILE, decode, grid
from .repair import blind_square


def components():
    out = {}
    for a, b in combinations(range(4), 2):
        nodes = {(i, j) for i, j in np.ndindex(4, 4) if TILE[i, j] in (a, b)}
        lengths = []
        while nodes:
            head = nodes.pop()
            todo = [head]
            size = degree = 0
            while todo:
                i, j = todo.pop()
                size += 1
                neighbors = set()
                for u, v in [
                    ((i + 1) % 4, j),
                    ((i - 1) % 4, j),
                    (i, (j + 1) % 4),
                    (i, (j - 1) % 4),
                ]:
                    assert TILE[u, v] != TILE[i, j]
                    if TILE[u, v] in (a, b):
                        neighbors.add((u, v))
                assert len(neighbors) <= 2
                degree += len(neighbors)
                todo.extend(neighbors & nodes)
                nodes -= neighbors
            assert degree == 2 * (size - 1) and size <= 4
            lengths.append(size)
        out[f"{a}{b}"] = sorted(lengths)
    return out


def checks():
    rng = np.random.default_rng(80139)
    examples = []
    for d, L in [(1, 111), (2, 27), (3, 13), (4, 12), (5, 6)]:
        shape = (L,) * d
        a = rng.integers(1, 100, size=shape)
        weights = [
            rng.integers(0, 100, size=list(shape[:j]) + [L - 1] + list(shape[j + 1 :]))
            for j in range(d)
        ]
        Y = readout(a, weights, masks(shape))
        for stable in [True, False]:
            obs, edges = identify(Y if stable else Y[:-1], stable)
            assert np.array_equal(obs, a) and all(
                np.array_equal(e, f) for e, f in zip(edges, weights)
            )
        examples.append([d, L, period(d)])
    L = 9
    c, e = grid(L)
    K = np.diag(rng.integers(100, 300, L * L).astype(float))
    for i, j in e:
        w = rng.integers(0, 200)
        K[i, j] = K[j, i] = -w
        K[i, i] += w
        K[j, j] += w
    assert np.array_equal(decode(K @ H4[c]), K)
    err = float(abs(inverse_tasks(task_basis(K, L), L) - K).max())
    assert err < 1e-8
    y, a = blind_square()
    assert not y.any() and (a == 2).all()
    return {
        "torus_paths_vertices": components(),
        "dimension_side_period": examples,
        "six_task_roundoff": err,
        "blind_square_uniform_reading": a.tolist(),
    }


if __name__ == "__main__":
    print(json.dumps(checks(), indent=2))
