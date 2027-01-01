"""Blind spatial control, ideal geometry and consistency of the frozen study."""

import json
from itertools import permutations
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from wrist.bound import report, solve
from wrist.design import blind, choose, frame, log, plan, tilt
from wrist.score import ROOT, load, score


def test_rotation_jacobian():
    rng = np.random.default_rng(422)
    w = rng.normal(size=(5, 3))
    x = rng.normal(size=5) * 0.3
    R, J = frame(w, x)
    for e, axis in zip(np.eye(5), J.T, strict=True):
        other = frame(w, x + 1.0e-7 * e)[0]
        np.testing.assert_allclose(log(other @ R.T) / 1.0e-7, axis, atol=1.0e-8)


def test_level_blind_then_inclined():
    c = np.array([[0.0, 0.0, -0.003], [0.0, 0.0, 0.006]])
    first = SimpleNamespace(local=np.array([0.08, 0.02]), mass=0.8)
    obs = [(np.array([0.0, 0.0, 1.0]), np.zeros(2))]
    initial = choose(c, first, 0.56, obs)
    assert not initial["enough"] and initial["hidden"]
    up = tilt(c, first, obs, initial)
    h = np.r_[up, np.sqrt(1 - up @ up)]
    y = (
        np.cross(np.r_[first.local, 0.015], h)[2]
        * first.mass
        * 9.81
        * np.array([-0.86, 0.94])
    )
    obs.append((h, y))
    final = choose(c, first, 0.56, obs)
    assert final["enough"]
    assert list(final["order"]) == [1, 0]
    assert abs(final["q"] @ np.array([-0.86, 0.94]) - 0.56) < 0.001


def test_spatial_kinematics_and_uniform_order_symmetry():
    w = Rotation.from_rotvec([0.61, -0.75, 0.31]).as_matrix()
    target = Rotation.from_rotvec([0.0, 0.0, 0.63]).as_matrix()
    x = plan(w, 0.63)
    R = frame(w, x)[0]
    assert np.linalg.norm(log(R @ target.T)) < 1.0e-6
    assert np.linalg.norm(log(frame(w[::-1], x[::-1])[0] @ target.T)) > 0.05
    np.testing.assert_allclose(blind(w, 0.63), blind(w[::-1], 0.63)[::-1], atol=2.0e-6)


@pytest.mark.parametrize("n", [2, 3, 4, 5])
def test_cyclic_conjugation_and_lower_bound(n):
    rng = np.random.default_rng(531 + n)
    beta = 0.56
    target = Rotation.from_rotvec([0.0, 0.0, beta]).as_matrix()
    axes = rng.normal(size=(n, 3))
    axes /= np.linalg.norm(axes, axis=1)[:, None]
    lower = solve(axes, beta)
    x = rng.uniform(-1.0, 1.0, n)
    R = frame(axes, x)[0]
    cycled = frame(np.roll(axes, -1, axis=0), np.roll(x, -1))[0]
    P = Rotation.from_rotvec(axes[0] * x[0]).as_matrix()
    np.testing.assert_allclose(P.T @ R @ P, cycled, atol=1.0e-13)
    dist = np.linalg.norm(log(target.T @ P.T @ target @ P))
    rhs = 4 * np.arcsin(
        np.sin(beta / 2) * abs(np.sin(x[0] / 2)) * np.linalg.norm(axes[0, :2])
    )
    assert abs(dist - rhs) < 1.0e-12
    for action in (x, plan(axes, beta), blind(axes, beta)):
        assert (
            lower
            <= max(
                np.linalg.norm(log(target.T @ frame(axes[list(s)], action[list(s)])[0]))
                for s in permutations(range(n))
            )
            + 1.0e-9
        )
    assert solve(np.tile([0.0, 0.0, 1.0], (n, 1)), beta) == 0.0


def test_records_and_posthoc_analysis():
    ds = load()
    assert [d["seed"] for d in ds] == [
        117000 + 5 * i + j for i in (0, 1, 2, 3, 4, 6, 7) for j in range(5)
    ]
    assert score(ds) == json.loads((ROOT / "scores.json").read_text())
    assert report(ds) == json.loads((ROOT / "bounds.json").read_text())
    for d in ds:
        if d["reads"]:
            assert not any(r["enough"] for r in d["reads"][:-1])
            if "ordered" in d["branches"]:
                last = d["reads"][-1]
                assert last["enough"]
                np.testing.assert_allclose(
                    last["q"], d["branches"]["ordered"]["command"]
                )


def test_angular_derivative_and_pair_ledger():
    from sweep.weak import windows
    from wrist.calibration import angular
    from wrist.paired_score import compare

    rng = np.random.default_rng(250)
    w = rng.normal(size=(4, 3)) * 0.4
    grid = np.arange(540)[:, None]
    q = 0.12 * np.cos(grid * rng.uniform(0.006, 0.025, size=4))
    direction = rng.normal(size=w.shape)
    H = windows(len(q) - 2, width=100, stride=30)
    _, jac = angular(w, q, H)
    eps = 1.0e-5
    numeric = (
        angular(w + eps * direction, q, H)[0] - angular(w - eps * direction, q, H)[0]
    ) / (2 * eps)
    np.testing.assert_allclose(
        jac @ direction.ravel(), numeric, rtol=1.0e-6, atol=1.0e-5
    )
    ds = load(ROOT / "paired")
    assert [d["seed"] for d in ds] == [
        118000 + 5 * i + j for i in (0, 1, 2, 3, 4, 6, 7) for j in range(5)
    ]
    assert compare(ds) == json.loads((ROOT / "paired_scores.json").read_text())
    for d in ds:
        for policy in d["policies"].values():
            if "ordered" in policy["branches"]:
                last = policy["reads"][-1]
                assert last["enough"]
                np.testing.assert_allclose(
                    last["q"], policy["branches"]["ordered"]["command"]
                )
