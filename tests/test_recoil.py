import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from recoil.follow import summary as paired
from recoil.policy import balance, cargo, com, hinge, infer_tree, observe, trees
from recoil.report import summary


def test_three_mixed_poses_and_reordered_rotations():
    rng = np.random.default_rng(712)
    c, p = rng.normal(size=(2, 3))
    a = 0.75
    empty = []
    loaded = []
    for _ in range(3):
        unknown = rng.normal(size=3)
        for x, y, tape in (
            (c, unknown, empty),
            (a * c + (1 - a) * p, a * unknown + (1 - a) * p, loaded),
        ):
            H = Rotation.random(random_state=rng).as_matrix() - np.eye(3)
            tape.append((H @ x + x - y, H))
    x, rank, _, err, L = balance(empty, loaded)
    assert rank == 7 and err < 1.0e-12
    np.testing.assert_allclose(x, np.r_[a, a * c + (1 - a) * p, a * c])
    assert np.linalg.matrix_rank(L[:6, 1:]) == 6


def test_cargo_can_move_independently_of_the_last_holder():
    rng = np.random.default_rng(16)
    c, h, v = rng.normal(size=(3, 3))
    R = Rotation.random(random_state=rng).as_matrix()
    theta = 0.17
    d = c - R @ (c + h) - theta / (1 - theta) * v
    np.testing.assert_allclose(cargo(d, R, c, h, theta), v)


def test_stationary_endpoints_remove_bias_in_rotating_axes():
    rng = np.random.default_rng(981)
    R = Rotation.from_rotvec(rng.normal(0, 0.15, (660, 3)))
    v = rng.normal(0, 0.1, (661, 3))
    v[[0, -1]] = 0
    a = R.inv().apply(np.diff(v, axis=0) / 0.002) + np.array([0.4, 0.09, -0.04])
    _, _, _, d = observe((np.zeros(6), R.as_quat(scalar_first=True), a))
    np.testing.assert_allclose(d, 0.002 * v.sum(axis=0), atol=1.0e-12)


def test_signed_axes_and_unordered_tree_against_direct_recursion():
    p = np.array([2, 0, -1, 0, 1, -1])
    rng = np.random.default_rng(120)
    w = Rotation.random(len(p), random_state=rng).apply([1.0, 0.0, 0.0])
    r = rng.normal(size=(6, 3))

    def forward(q):
        R = Rotation.from_rotvec(q[:, None] * w)

        def subtree(i):
            value = r[i].copy()
            for j in np.flatnonzero(p == i):
                value += subtree(j)
            return R[i].apply(value)

        return sum(subtree(i) for i in np.flatnonzero(p == -1))

    c = forward(np.zeros(6))
    y = np.array([forward(q) - c for q in np.vstack((np.eye(6), -np.eye(6))) * 0.6])
    h, k, axes = hinge(y[:6], y[6:], 0.6)
    np.testing.assert_allclose(w, axes)
    Q = rng.uniform(-0.7, 0.7, (3, 6))
    Y = np.array([forward(q) - c for q in Q])
    assert np.unique(trees(6)[0], axis=0).shape == (16807, 6)
    np.testing.assert_array_equal(infer_tree(Q, Y, h, k, axes)[0], p)
    np.testing.assert_allclose(com(Q[1], p, h, k, axes), Y[1])


def test_frozen_groups_are_disjoint_and_reports_match():
    seen = set()
    for name, table, fn in [
        ("scores", "report", summary),
        ("closure", "paired", paired),
    ]:
        rows = json.loads(Path("recoil", name + ".json").read_text())
        expected = json.loads(Path("recoil", table + ".json").read_text())
        for row in rows:
            assert row["seed"] not in seen
            seen.add(row["seed"])
        for g, v in expected.items():
            actual = fn([r for r in rows if r["group"] == g])

            def check(a, b):
                if isinstance(b, dict):
                    assert a.keys() == b.keys()
                    for key in b:
                        check(a[key], b[key])
                else:
                    np.testing.assert_allclose(a, b, rtol=1.0e-10, atol=1.0e-15)

            check(actual, v)
    assert len(seen) == 296
