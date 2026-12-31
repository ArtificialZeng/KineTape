"""Exact small forests, static twin witness and stored first encounters."""

import json
from itertools import product

import numpy as np

from arbor.infer import path, recover
from arbor.score import ROOT, load, summary
from arbor.twins import GEAR_DIAGONAL, RATIO, D


def test_small_forests():
    # All 1296 labeled five-shaft forests with an implicit carrier.
    n = 5
    count = 0
    g = np.array([-0.72, 0.89, -1.1, 0.68, 0.95])
    I = np.array([0.006, 0.001, 0.0025, 0.0017, 0.005])
    for parents in product(range(-1, n), repeat=n):
        H = np.zeros((n, n))
        for j in range(n):
            v = j
            while v != -1 and not H[j, v]:
                H[j, v] = 1
                v = parents[v]
            if v != -1:
                break
        else:
            count += 1
            J = H * g
            c = J.T @ I
            M = J.T @ (I[:, None] * J) + np.diag(np.arange(1, n + 1))
            candidates = recover(c, M, threshold=1.0e-10)
            assert parents in [tuple(p) for p in candidates]
            assert len(candidates) == 2 ** sum(H.sum(axis=0) == 2)
            # Choose a terminal surface with the longest ancestry.
            j = np.argmax(H.sum(axis=1))
            chain = path(c, J[j])
            assert chain[-1] == j
            assert [parents[i] for i in chain] == [-1, *chain[:-1]]
            possible = recover(c, M, J[j], threshold=1.0e-10)
            assert parents in [tuple(p) for p in possible]
            for p in possible:
                assert list(p[chain]) == [-1, *chain[:-1]]
    assert count == 1296


def test_ambiguous_pair_has_same_reflected_inertia():
    C = RATIO * D
    np.testing.assert_allclose(C, C[::-1])
    assert min(GEAR_DIAGONAL / RATIO**2 - D) > 0.0
    M = np.array(
        [[GEAR_DIAGONAL, RATIO.prod() * D[1]], [RATIO.prod() * D[1], GEAR_DIAGONAL]]
    )
    assert len(recover(C, M)) == 2
    for order in (np.array([0, 1]), np.array([1, 0])):
        g = RATIO[order]
        np.testing.assert_array_equal(path(C, g), order)
        assert len(recover(C, M, g)) == 1


def test_archived_inference():
    rows = load()
    assert summary(rows) == json.loads((ROOT / "scores.json").read_text())
    for r in rows:
        c, M, gain, ports = [np.asarray(r[k]) for k in ("c", "M", "gain", "ports")]
        assert ports[path(c, gain)].tolist() == r["chain"]
        for key, g in (("empty", None), ("loaded", gain)):
            assert [
                np.where(t < 0, -1, ports[t]).tolist() for t in recover(c, M, g)
            ] == r[key]
