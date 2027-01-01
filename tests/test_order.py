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


def test_all_paths_and_maximal_sets():
    from order.robust import choices, completions

    D = np.zeros((6, 6, 6))
    D[1, 0, 2] = D[0, 1, 2] = 1
    seq = list(completions(D, list(range(6)), 0.5))
    assert len(seq) == 480
    assert all(p.index(2) > min(p.index(1), p.index(0)) for p in seq)
    assert list(choices(8, [(5, 6), (5, 7)])) == [list(range(6)), [0, 1, 2, 3, 4, 6, 7]]


def test_order_independence():
    from order.robust import destinations, plan, product

    n = 7
    # Two motors can rotate about different axes.
    # Their order can matter if both remain active.
    P = np.zeros((n, 3))
    P[:3] = np.eye(3)
    W = np.zeros_like(P)
    W[3:6] = np.eye(3)
    W[6, 0] = 1
    D = np.zeros((n, n, n))
    for i in range(n - 1):
        D[i, i, i + 1] = 1.0
    D[5, 5, 6] = 0.1
    for i in range(5):
        D[i, i, 6] = 1.0
    start, dq = np.zeros((2, n))
    ids = np.arange(n)
    z = np.array([0.0, 0.0, 1.0])
    q = np.zeros(n)
    q[5:] = 0.3
    row, y = plan(D, W, P, z, np.zeros(n, bool), start, dq, 0.04, q)
    assert row["stop"] == "reroute"
    assert row["best"]["cost"] < 0.01
    assert y[5] * y[6] == 0
    t = factors(W, P, y, dq)
    paths = [ids, np.r_[ids[:5], 6, 5]]
    a, b = [product(t, p) for p in paths]
    np.testing.assert_allclose(a[0], b[0])
    np.testing.assert_allclose(a[1], b[1])
    target = destinations(W, P, start, dq, 0.04, z, paths)
    np.testing.assert_allclose(target[0][0], 0.04 * z)
    row, _ = plan(D * 0, W, P, z, np.zeros(n, bool), start, dq, 0.04, q)
    assert row["stop"] == "overflow"


def test_reach_contraction_keeps_feasible_points():
    from order.reach import contract, search
    from order.robust import product

    rng = np.random.default_rng(92077)
    for n in (6, 7):
        W, P = rng.normal(size=(2, n, 3))
        W[2] = 0
        P *= 0.2
        v = rng.uniform(-0.45, 0.45, n)
        p, Q, _ = product(factors(W, P, v, np.zeros_like(v)), range(n))
        h = rng.uniform(0.1, 1, (100, n)) * np.geomspace(0.5, 1e-6, 100)[:, None]
        c = v + rng.uniform(-1, 1, (100, n)) * h
        for _ in range(3):
            c, h = contract(
                W,
                P,
                p + np.array([0.0009, 0, 0]),
                Rotation.from_rotvec([0, 0.008, 0]).as_matrix() @ Q,
                c,
                h,
            )
            assert len(c) == 100
            assert np.all(abs(v - c) <= h + 1e-12)
    assert search(np.zeros((6, 3)), np.zeros((6, 3)), np.ones(3), np.eye(3)) == [[1, 0]]


def test_records_and_matched_controls():
    from pathlib import Path

    from order.report import read, report
    from order.summary import additional
    from order.view import build

    a, b, c, d = [read(k) for k in ("scores", "archive", "robust", "audit")]
    assert report(a, b, c, d) == read("report")
    edges, controls, local = map(read, ("boundary", "controls", "shortcut"))
    assert additional(a, controls, edges) == read("summary")
    assert [r["seed"] for r in a] == list(range(480610, 480640))
    assert [r["seed"] for r in b] == list(range(369700, 369720))
    for row, z in zip(a, controls, strict=True):
        for k in ("peel", "threshold", "dp"):
            src = z[k]["source"]
            seq = {"old": "tree", "new": "order"}.get(src, src)
            assert row[seq] == row[k]
            d = row[src] if src in ("old", "new") else z[src + "_run"]
            assert d["pass"] == z[k]["pass"]
    for r in edges:
        if r["decision"] == "excluded":
            assert not r["commit"] and r["estimated_boxes"][-1][1] == 0
        if r["decision"] == "visit":
            assert r["estimated_boxes"][-1][1] > 0
        if "forced" in r:
            f = r["forced"]
            assert f["ok"] == (f["mm"] <= 1 and f["deg"] <= 0.5)
            assert r["pass"] == (r["commit"] and f["ok"] and r["pull"] is None)
    assert len(local) == sum(r["decision"] in ("visit", "excluded") for r in edges)
    view = Path(__file__).resolve().parents[1] / "results" / "order.html"
    assert build(a, read("traces"), c, read("report"), edges, local) == view.read_text()
