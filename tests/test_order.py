"""Exhaustive tests for small instances and independent simulator checks."""

from itertools import permutations

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from order.envelope import allowance, ambiguous, factors, thresholds
from order.peel import bounds, partial, peel, violation
from order.study import ratios
from plumb.rig import Machine
from tare.goal import LEAD, TIP


@pytest.mark.parametrize("n", [2, 3, 4, 5])
def test_bottlenecks(n):
    rng = np.random.default_rng(734 + n)
    D = rng.integers(10, size=(n + 2,) * 3)
    ids = rng.permutation(n + 2)[:n]
    path, record = peel(D, ids)
    scores = sorted((violation(D, list(p)), p) for p in permutations(ids))
    assert bounds(record) == (scores[0][0], scores[1][0])
    assert violation(D, path) == scores[0][0]
    C = thresholds(D, ids)
    for i, j in permutations(range(n), 2):
        exact = next(v for v, p in scores if p.index(ids[i]) < p.index(ids[j]))
        assert C[i, j] == exact
    for eps in {v for v, _ in scores}:
        ok = [p for v, p in scores if v <= eps]
        must = {
            (i, j)
            for i, j in permutations(ids, 2)
            if all(p.index(i) < p.index(j) for p in ok)
        }
        assert set(partial(D, path, eps)) == must
        assert len(ambiguous(C, eps)) == n * (n - 1) // 2 - len(must)
    with pytest.raises(ValueError):
        ambiguous(C, scores[0][0] - 1)


def test_interior_disjunction():
    D = np.zeros((3, 3, 3))
    D[0, 1, 2] = D[1, 0, 2] = 1.0
    C = thresholds(D, [0, 1, 2])
    assert len(ambiguous(C, 0)) == 3
    assert violation(D, [2, 0, 1]) == 1


def sensor(r, m, q):
    d = mj.MjData(m)
    d.qpos[:] = r.map @ q
    mj.mj_forward(m, d)
    H = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, H)
    return r.map.T @ H @ r.map, r.map.T @ d.qfrc_bias


@pytest.mark.parametrize("seed", [12000, 12001, 12003, 12005])
def test_physics(seed):
    r = Machine(seed, 6 + seed % 5)
    A, a = sensor(r, r.empty, np.zeros(r.n))
    B, b = sensor(r, r.full, np.zeros(r.n))
    ids = np.flatnonzero((B - A).diagonal() > 1e-10)
    assert sorted(r.path) == ids.tolist()
    for j, expected in ratios(r).items():
        i = int(j)
        assert a[i] / (b[i] - a[i]) == pytest.approx(expected)
    h = 1e-5
    D = np.stack(
        [
            (sensor(r, r.full, q)[0] - sensor(r, r.full, -q)[0]) / (2 * h)
            for q in h * np.eye(r.n)
        ],
        axis=-1,
    )
    assert violation(abs(D), r.path) < 1e-8
    C = thresholds(abs(D), ids)
    assert all(
        C[i, j] < 1e-8
        for i, j in permutations(range(len(ids)), 2)
        if list(r.path).index(ids[i]) < list(r.path).index(ids[j])
    )


def test_task_bound():
    from plumb.algebra import Frame, moving

    rng = np.random.default_rng(3291)
    W, P = rng.normal(size=(2, 4, 3))
    W[:2] = 0
    start, dq, q = rng.normal(size=(3, 4)) * 0.18
    a = allowance(W, P, [(0, 1)], q, start, dq)
    assert np.max(a) < 1e-14
    _R, _t, F, u = factors(W, P, start, dq)
    h = 1e-6
    plus = factors(W, P, start + h * dq, dq)
    minus = factors(W, P, start - h * dq, dq)
    for i, v in enumerate((F, u)):
        np.testing.assert_allclose((plus[i] - minus[i]) / (2 * h), v, atol=1e-9)

    def residual(p):
        f = Frame(W[p], P[p], np.array([0.0, 0.0, 1.0]), None, None, p, 0, 0, 0, None)

        def forward(x):
            return moving(f, x[p])

        x, Q = forward(start)
        v = (forward(start + h * dq)[0] - forward(start - h * dq)[0]) / (2 * h)
        y, U = forward(q)
        z = f.up
        T = Rotation.from_rotvec(TIP * np.cross(z, v)).as_matrix() @ Q
        return np.array(
            [
                np.linalg.norm(y - x - 0.03 * z - LEAD * v),
                Rotation.from_matrix(U @ T.T).magnitude(),
            ]
        )

    init = residual(np.arange(4))
    for p in permutations(range(4)):
        pairs = [
            (i, j)
            for i, j in permutations(range(4), 2)
            if i < j and p.index(i) > p.index(j)
        ]
        limit = allowance(W, P, pairs, q, start, dq).sum(axis=0)
        assert np.all(abs(residual(np.array(p)) - init) <= limit + 1e-9)
