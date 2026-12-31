import numpy as np
import pytest

from choice.cycles import obstruction, reversal
from relay.model import grid


def test_support_reversal():
    k, costs = reversal()
    np.testing.assert_array_equal(k[0].diagonal(), k[1].diagonal())
    np.testing.assert_array_equal(k[0].sum(axis=1), k[1].sum(axis=1))
    np.testing.assert_array_equal(costs, [[5, 6], [6, 5]])
    edges = grid(3)[1]
    sides = np.indices((3, 3)).sum(axis=0).ravel() % 2
    c = obstruction(sides, edges, {0, 1, 7})
    assert c[0] == c[-1] == 0
    # The force at an idle site can change but cannot dominate with one neighbor.
    assert obstruction(sides, edges, {0}) is None
    assert obstruction(sides, edges, {1, 5}) is not None
    assert obstruction(sides, edges, {0, 1, 2, 3, 4, 5, 6, 7, 8}) is None
    assert obstruction(sides, [(0, 1), (1, 2), (1, 4)], {0, 1}) is None
    with pytest.raises(ValueError):
        obstruction(sides, [(0, 4)], {0})


def test_triangle_balance_and_score():
    pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from carried.trial import geometry
    from choice.hold import inertia
    from choice.screen import masses
    from choice.select import cost, load, triangles

    L = 6
    n = L * L
    meta = {"L": L, "mass": 1.05, "com": [0.005, -0.006]}
    eligible = np.ones(n, dtype=bool)
    eligible[1::5] = False
    opts = triangles(L, eligible, meta["com"], meta["mass"])
    ids, p = opts
    assert len(ids) > 0 and eligible[ids].all()
    xy = geometry(L)
    w = meta["mass"] * 9.81
    np.testing.assert_allclose(p.sum(axis=1), w)
    np.testing.assert_allclose(
        np.einsum("ij,ijk->ik", p, xy[ids]) / w, np.tile(meta["com"], (len(ids), 1))
    )
    K = np.diag(np.linspace(140, 230, n))
    for j, (a, b) in enumerate(grid(L)[1]):
        t = 100.0 + 2 * j
        K[a, a] += t
        K[b, b] += t
        K[a, b] = K[b, a] = -t
    Q = np.stack([load(n, opts, i) for i in range(len(ids))])
    np.testing.assert_allclose(
        np.max(abs(0.018 * (Q > 0) @ K + Q), axis=1), cost(K.diagonal(), opts)
    )
    np.testing.assert_allclose(masses(meta, ids), [inertia(meta, t) for t in ids])
    assert len(triangles(L, ~np.ones(n, dtype=bool), meta["com"], meta["mass"])[0]) == 0
