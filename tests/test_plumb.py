"""Theory-level checks independent of the noisy study outcomes."""

import json
from pathlib import Path

import numpy as np
import pytest

from plumb.jacobi import design, solve
from plumb.pairs import compare
from plumb.report import report

ROOT = Path(__file__).resolve().parents[1] / "plumb"
EXAMPLE = np.array(
    [
        [-1, 0, 0, 0, 1, 1],
        [-1, 1, 1, 0, 0, 1],
        [-1, 1, 1, -1, -1, 0],
        [1, 0, 0, 0, -1, 1],
        [0, 1, -1, -1, 0, 0],
        [1, 1, 0, 1, -1, -1],
    ]
)


def test_exact_ranks():
    pytest.importorskip("sympy")
    from plumb.witness import witness

    assert witness(EXAMPLE) == (70, 75, 67, 82)


def test_nullity():
    X = np.random.default_rng(625).normal(size=(10, 6))
    for n, d in zip(range(6, 11), (20, 10, 4, 1, 0), strict=True):
        assert 90 - np.linalg.matrix_rank(design(X[:n])) == d


def test_extract_alternating_law():
    # Construct the derivative in physical coordinates, without using the design.
    p, w = EXAMPLE[:, :3], EXAMPLE[:, 3:]
    diff = np.zeros((6, 6, 6))
    for k in range(6):
        for i in range(k):
            linear = np.cross(w[i], p[k]) - np.cross(w[k], p[i])
            angular = np.cross(w[i], w[k])
            diff[i, :, k] = p @ linear + w @ angular
    T, linear, add, _ = solve(EXAMPLE.astype(float), diff + diff.swapaxes(0, 1))
    assert (linear, add) == (75, 15)
    rng = np.random.default_rng(675)
    u, v = rng.normal(size=(2, 6))
    target = np.r_[
        np.cross(u[3:], v[:3]) - np.cross(v[3:], u[:3]), np.cross(u[3:], v[3:])
    ]
    assert np.allclose(np.einsum("i,j,ijk->k", u, v, T), target, atol=1.0e-9)


def test_finite_differences_and_transfer():
    mj = pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from plumb.algebra import decode, moving
    from plumb.rig import Machine
    from plumb.study import align

    # An oracle used only in this test. No learning code receives these models.
    r = Machine(113, 6)
    a = r.path

    def coefficients(x):
        def measure(m):
            d = mj.MjData(m)
            d.qpos[:] = r.map[:, a] @ x
            mj.mj_forward(m, d)
            raw = np.empty((m.nv, m.nv))
            mj.mj_fullM(m, d, raw)
            return r.map[:, a].T @ raw @ r.map[:, a], r.map[:, a].T @ d.qfrc_bias

        A, h = measure(r.full)
        B, f = measure(r.empty)
        return A - B, (h - f) / 9.81

    G, h = coefficients(np.zeros(6))
    D = np.stack(
        [
            (coefficients(x)[0] - coefficients(-x)[0]) / 2.0e-5
            for x in np.eye(6) * 1.0e-5
        ],
        axis=2,
    )
    model = decode(G, D, h, np.arange(6))
    assert model.rank == 90 and np.isclose(model.mass, r.mass)
    w = r.W[a]
    p = r.V[a] + np.cross(w, r.home)
    O, e, f = align(model.P, model.W, model.up, p, w)
    assert max(max(e), max(f)) < 1.0e-5
    q = np.linspace(-0.33, 0.26, r.n)
    point, R = r.pose(q)
    shift, S = moving(model, q[a])
    np.testing.assert_allclose(point, r.home + shift @ O, atol=1.0e-6)
    np.testing.assert_allclose(R, O.T @ S @ O, atol=1.0e-6)
    c = np.linalg.solve(G, h)
    b = -np.linalg.solve(G, (D @ c) @ c - 0.5 * np.einsum("ijk,i,j->k", D, c, c))
    np.testing.assert_allclose(c @ w, 0.0, atol=1.0e-10)
    np.testing.assert_allclose(c @ p, [0.0, 0.0, 1.0], atol=1.0e-10)
    errors = []
    for H in (0.001, 0.0005):
        q = np.zeros(r.n)
        q[a] = H * c + 0.5 * H**2 * b
        point, R = r.pose(q)
        errors.append(
            np.linalg.norm(point - r.home - [0.0, 0.0, H])
            + np.linalg.norm(R - np.eye(3))
        )
    assert 7 < errors[0] / errors[1] < 9


def test_frozen_outcomes():
    def read(f):
        return json.loads((ROOT / f).read_text())

    records = read("scores.json")
    paired = read("paired.json")
    assert len(records) == 140 and len(paired) == 80
    assert report(records) == read("report.json")
    assert compare(paired) == read("comparison.json")
    for r in records + paired:
        for result in r["actions"].values():
            assert result["success"] == (result["mm"] <= 1.0 and result["deg"] <= 0.5)
        assert r["commit"] == (r["history"][-1]["decision"] == "commit")
        assert r["passed"] == (r["commit"] and r["actions"]["proposed"]["success"])
        assert r["exact"] == (r["actual"] == r["inferred"])
        assert r["support"] == (set(r["path"]) == set(r["order"]))
