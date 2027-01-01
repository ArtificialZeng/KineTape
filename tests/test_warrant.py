"""Tests of the response law, error propagation and numerical witness checks."""

import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from screw.order import canonical, diff, family, pose, predict
from screw.plant import Rig
from warrant.action import effort_radius, envelope
from warrant.calibrate import halfwidth
from warrant.check import verify
from warrant.drive import transit
from warrant.identify import bound, inverse_box
from warrant.load import BASIS
from warrant.path import candidate
from warrant.slabs import Unresolved, compact, enclose, expand

ROOT = Path(__file__).resolve().parents[1] / "warrant"


@pytest.fixture(scope="module")
def example():
    cap = 0.0001
    r = Rig(111, cap)
    x = np.array([0.23, -0.14, 0.17])
    _, X0, y = transit(r, -x, np.zeros(3), 2.4, 240, False)
    _, X, z = transit(r, np.zeros(3), x, 1.2, 240, True)
    body = bound(X0, y, X, z, cap)
    return r, body, cap


def test_projection_untrusted_search():
    rng = np.random.default_rng(810)
    X = rng.normal(size=(231, 7))
    b = rng.normal(size=7)
    dirs = rng.normal(size=(4, 7))
    y = X @ b + rng.uniform(-0.01, 0.01, len(X))
    pairs = []
    center, width = enclose(X, y, 0.01, dirs, archive=pairs)
    assert np.all(abs(dirs @ b - center) <= width)
    data = compact(pairs)
    data["dual"] *= 0.95
    c, w = enclose(X, y, 0.01, dirs, source=expand(data))
    assert np.all(abs(dirs @ b - c) <= w) and np.all(w > width)
    with pytest.raises(Unresolved):
        enclose(np.zeros_like(X), y, 0.01, dirs)


def test_wrench_basis():
    rng = np.random.default_rng(905)
    from screw.infer import regressors

    path = candidate(np.zeros(3), np.ones(3), 1.2, 47, 4)
    X = regressors(*path)
    points = rng.normal(size=(15, 3))
    h = points.sum(axis=0)
    S = points.T @ points
    I = np.trace(S) * np.eye(3) - S
    theta = np.r_[len(points), h, I.diagonal(), I[0, 1], I[1, 2], I[2, 0]]
    for x, w, expected in zip(X, path[4], X @ (BASIS @ theta), strict=True):
        force = x[:3] + np.cross(x[3:6], points) + np.cross(w, np.cross(w, points))
        summed = np.r_[force.sum(axis=0), np.cross(points, force).sum(axis=0)]
        np.testing.assert_allclose(summed, expected, atol=1.0e-10)


def test_path_progress_and_limits():
    end = np.array([0.22, -0.13, -0.031])
    R, p, v, a, w, dw = candidate(np.zeros(3), end, 1.2, 1001, 3)
    assert np.all(np.diff(p @ end) > 0)
    for h in (v, a, w, dw):
        np.testing.assert_allclose(h[[0, -1]], 0.0, atol=1.0e-9)
    np.testing.assert_allclose(R[-1], np.eye(3), atol=1.0e-10)


def test_box_inverse_contains_extreme_signs():
    rng = np.random.default_rng(56)
    M = np.eye(6) + 0.03 * rng.normal(size=(6, 6))
    b = rng.normal(size=(3, 6))
    E = 0.01 * rng.random((6, 6))
    r = 0.01 * rng.random((3, 6))
    c, w = inverse_box(M, E, b, r)
    for _ in range(18):
        D = M + rng.choice([-1, 1], size=M.shape) * E
        v = b + rng.choice([-1, 1], size=r.shape) * r
        assert np.all(abs(np.linalg.solve(D, v.T).T - c) <= w)
    with pytest.raises(Unresolved):
        inverse_box(M, np.ones_like(E), b, r)


def test_body_and_idle_effects(example):
    r, body, cap = example
    m = body.model
    a = m.active
    assert set(a) == set(r.active)
    assert len(a) < r.n
    assert abs(m.mass - r.mass) <= body.dm
    assert np.linalg.norm(m.lever - r.lever) <= body.dr
    assert np.all(np.linalg.norm(m.W[a] - r.W[a], axis=1) <= body.dw[a])
    true = r.V[a] + np.cross(r.W[a], r.lever)
    assert np.all(np.linalg.norm(body.p[a] - true, axis=1) <= body.dp[a])
    rng = np.random.default_rng(665)
    order = np.array([canonical(r.active, r.kind)])
    for _ in range(9):
        q = rng.uniform(-0.11, 0.11, r.n)
        R = Rotation.random(random_state=rng).as_matrix()
        actual = r.measure(R, *np.zeros((5, 3)), q)[6 + a]
        predicted = predict(m, order, q, R[2])[0]
        assert np.all(abs(actual - predicted) <= effort_radius(body, order, q, cap)[0])


def test_pose_bound_and_false_witness(example):
    r, body, cap = example
    rng = np.random.default_rng(424)
    for _ in range(20):
        q = rng.uniform(-0.35, 0.35, r.n)
        held = q + 0.00015 * rng.choice([-1.0, 1.0], size=r.n)
        delta = diff(r.pose(held), pose(body.model, r.active, q))
        e = [0.15 * np.linalg.norm(delta[:3]), np.linalg.norm(delta[3:])]
        assert np.all(e <= envelope(body, r.active, q))
    orders = family(body.model)
    assert len(orders) > 1
    with pytest.raises(ValueError, match="lost alternative"):
        verify(body, r.goal, [0, 0, 1], {"orders": orders[:-1]}, cap, None)


def test_calibration_quantile():
    x = np.zeros((400, 11))
    x[-1] = 0.004
    b = 0.002 / (halfwidth(x) - 1.0e-10)
    np.testing.assert_allclose((b**399 * (400 - 399 * b)) ** 11, 1.0e-4, rtol=1.0e-6)
    np.testing.assert_allclose(halfwidth(x), halfwidth(x + np.arange(11)))


def test_task_pair_has_same_history_and_separated_goals():
    a, b = json.loads((ROOT / "twins.json").read_text())["tasks"]
    assert a["direct"] and not b["direct"]
    assert [len(x["orders"]) for x in a["machines"]] == [24, 24]
    assert all(len(x["queries"]) == 1 for x in b["machines"])
    assert b["machines"][0]["orders"] != b["machines"][1]["orders"]
    assert a["machines"][0]["cmd"] == a["machines"][1]["cmd"]
    assert all(
        x["track_ok"] and np.all(np.asarray(x["actual"]) <= x["cover"])
        for t in (a, b)
        for x in t["machines"]
    )
