"""Closed-form identities, independent inverse dynamics and release invariants."""

import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from screw.guard import contrast
from screw.infer import cross, estimate, gravity_only, matrix, regressors
from screw.order import canonical, pose, predict
from screw.plant import Rig, motion
from screw.twins import Twin

ROOT = Path(__file__).resolve().parents[1] / "screw"


@pytest.mark.parametrize("k", [1, 2, 3])
def test_lift_and_rank(k):
    rng = np.random.default_rng(605)
    points = rng.normal(size=(25, 3))
    w = np.zeros(3) if k == 1 else np.array([0.35, -0.71, 0.14])
    v = np.array([0.1, 0.2, 0.3])
    if k == 2:
        v = np.cross(w, v)
    J = np.column_stack((cross(w), v))
    h = np.c_[points, np.ones(len(points))]
    G = h.T @ h @ J.T
    B = G[:3]
    Q = 0.5 * (B + B.T) - np.trace(B) * np.eye(3)
    c = np.cross(points, h @ J.T).sum(axis=0)
    coeff = np.r_[G[3], c, np.diag(Q), Q[0, 1], Q[1, 2], Q[2, 0], 0.112]
    result = matrix(coeff)
    np.testing.assert_allclose(result, np.diag([1.0, 1.0, 1.0, 0.1]) @ G, atol=1.0e-12)
    assert np.linalg.matrix_rank(result) == k
    np.testing.assert_allclose(J @ G, (J @ G).T, atol=2.0e-13)


def test_two_neutral_paths_and_goal_move():
    r = Rig(111, noise=0.0)
    t, u = motion(), motion(True)
    X0, X = regressors(*t), regressors(*u)
    for a, b in zip(t, u, strict=True):
        np.testing.assert_allclose(a[-1], b[0], atol=1.0e-11)
    y = np.stack([r.measure(*x) for x in zip(*t)])
    z = np.stack([r.measure(*x, q=np.zeros(r.n)) for x in zip(*u)])
    b = np.linalg.lstsq(X0, y, rcond=None)[0]
    np.testing.assert_allclose(X0 @ b, y, atol=1.0e-10)
    a = r.active
    for fn in (estimate, gravity_only):
        m = fn(b, X, z)
        assert np.array_equal(r.kind, m.kind)
        assert sorted(a) == list(m.active)
        np.testing.assert_allclose(m.W[a], r.W[a], atol=1.0e-9)
        np.testing.assert_allclose(m.V[a], r.V[a], atol=1.0e-9)
        q = np.zeros(r.n)
        q[a] = np.linspace(-0.2, 0.4, len(a))
        R = Rotation.from_rotvec([0.2, 0.4, -0.5]).as_matrix()
        obs = r.measure(R, *np.zeros((5, 3)), q)[6 + m.active]
        exp = predict(m, a[None, :], q, R[2])[0]
        np.testing.assert_allclose(exp, obs, atol=1.0e-9)
        for p, x in zip(pose(m, a, q), r.pose(q), strict=True):
            np.testing.assert_allclose(p, x, atol=1.0e-9)


def test_translation_equivalence():
    kind = np.array([1, 1, 1, 2, 3])
    assert canonical([1, 0, 4, 2, 3], kind) == (0, 1, 4, 2, 3)
    assert canonical([1, 4, 0, 2, 3], kind) != (0, 1, 4, 2, 3)


def test_ambiguous_twins_against_unseen_motion():
    a, b = Twin(False), Twin(True)
    rng = np.random.default_rng(87)
    for i in range(16):
        x = (
            Rotation.random(random_state=rng).as_matrix(),
            *rng.normal(size=(5, 3)),
            np.zeros(4) if i % 2 else None,
        )
        np.testing.assert_allclose(a.measure(*x), b.measure(*x), atol=1.0e-11, rtol=0.0)
    data = json.loads((ROOT / "twins.json").read_text())
    assert data["delta"] < 1.0e-10
    assert data["intervals"][0][1] < data["intervals"][1][0]
    for v in data["twins"]:
        assert v["truth"] == v["inferred"]
        assert v["hold"][1] < 0.015 < v["cross"][1]


def test_nonzero_common_row_orders_two_screws():
    # Homogeneous linear form z is the plane containing both intersecting axes.
    z = np.array([0.0, 0.0, 1.0, 0.0])
    a, b = [np.column_stack((cross(w), np.zeros(3))) for w in np.eye(3)[:2]]
    u, v = np.array([0.0, -1.0, 0.0]), np.array([1.0, 0.0, 0.0])
    np.testing.assert_array_equal(a.T @ u, z)
    np.testing.assert_array_equal(b.T @ v, z)
    P = np.diag([5.0, 3.0, 2.0, 1.0])
    for sign in (-1, 1):
        Ga = (2 * P + sign * np.eye(4)) @ a.T
        Gb = 2 * P @ b.T
        assert z @ (Ga @ u - Gb @ v) == sign


def test_guard_adversarial_offsets_and_prefix():
    rng = np.random.default_rng(185)
    X0, X = rng.normal(size=(2, 100, 13))
    b = rng.normal(size=(13, 10))
    y = X0 @ b + 0.003 * rng.choice([-1.0, 1.0], (100, 10))
    z = X @ b + 0.003 * rng.choice([-1.0, 1.0], (100, 10))
    z[:, 7] += 2 * X[:, 1]
    for j in [8, 32, 77, 100]:
        idx, lower = contrast(X0, y, X[:j], z[:j])
        assert list(idx) == [1]
        assert np.max(lower[[0, 2, 3]]) <= 0.003


def test_frozen_denominators_and_veto():
    rows = []
    for name, n in [("scores", 172), ("follow", 120), ("guard", 80)]:
        g = json.loads((ROOT / (name + ".json")).read_text())
        assert len(g) == n
        rows.extend(g)
        for x in g:
            if x["strict"]:
                assert x["delivery"] and x["ordered"]
            if "guard" in x:
                assert set(x["guard"]["enabled"]) <= set(x["true_order"])
                if "cmd" in x:
                    assert all(
                        not v or i in x["guard"]["enabled"]
                        for i, v in enumerate(x["cmd"])
                    )
    assert len({x["seed"] for x in rows}) == 372
    assert all(x["reason"] == "excitation" for x in rows[120:132])
