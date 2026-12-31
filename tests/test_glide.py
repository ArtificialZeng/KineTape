"""Exact rank, independent point dynamics, replay and launch gates."""

import json
from pathlib import Path

import numpy as np

from glide.batch import summarize
from glide.drive import DT, acceptable, replay, trajectory
from glide.dynamics import regressor
from glide.witness import AXES, CENTERS, exact_rank, example, stack
from stranger.sense import Body, Frame, Limits

DATA = Path(__file__).resolve().parents[1] / "glide" / "data"


def test_rational_lower_bound():
    matrix = np.vstack([stack(*state) for state in example()])
    assert matrix.shape == (60, 78)
    assert exact_rank(matrix) == 55 > 9 * 6


def test_spatial_and_distal_formulations_agree():
    edges = []
    for i, (a, c) in enumerate(zip(AXES, CENTERS, strict=True)):
        w = np.asarray(a) / 3
        edges.append((i, i + 1, i, "R", w, -np.cross(w, c), 0.0, 0.0))
    b = Body(Frame(np.zeros(6), None, None, None), edges, Limits())
    q, v, a = example()[4]
    X = regressor(b, np.array(q) * np.pi / 2, v, a)[0]
    # The exact witness uses full-unit nodes. Compare their common origin,
    # the three pure motor terms and their scaled linear combinations.
    Y = stack(q, v, a).astype(float)
    Y[:, -6:] *= np.pi / 2
    for i in range(6):
        x = X[:, i * 10 : i * 10 + 10]
        y = Y[:, i * 10 : i * 10 + 10]
        np.testing.assert_allclose(x[:, 0], y[:, 0], atol=1e-9)
        for j in range(1, 4):
            np.testing.assert_allclose(
                2 * (x[:, j] - x[:, j + 3]), y[:, j] - y[:, j + 3], atol=1e-9
            )
    np.testing.assert_allclose(X[:, -18:], Y[:, -18:], atol=1e-10)


def test_discrete_program_matches_transition():
    q, v, a = trajectory(
        np.array([0.31, -0.21]), np.array([1.2, 0.03]), np.array([-0.2, 0.3])
    )
    np.testing.assert_allclose(q[1:], q[:-1] + DT * v[1:], atol=1e-12)
    np.testing.assert_allclose(v[1:], v[:-1] + DT * a[:-1], atol=1e-12)
    np.testing.assert_allclose(v[-399:], 0.0, atol=1e-12)
    np.testing.assert_allclose(a[-399:], 0.0, atol=1e-9)


def test_screen_rejects_unseen_force_direction():
    diag = {"gap": 1.0e-3, "width": 0.0001, "rms": 0.0, "peak_q": 0.1, "ik": 0.0}
    assert not acceptable(diag)
    assert acceptable({**diag, "gap": 0})


def test_archived_decisions_and_sensor_only_replay():
    rows = [json.loads(s) for s in (DATA / "flight.jsonl").read_text().splitlines()]
    assert summarize(rows) == json.loads((DATA / "summary.json").read_text())
    r = next(x for x in rows if x["seed"] == 91021)
    b, end, forces, diag = replay({k: r[k] for k in ("packet", "goal", "rho")})
    assert acceptable(diag)
    assert [list(e) for e in b.labels] == r["labels"]
    np.testing.assert_allclose(end, r["end"], atol=1e-6)
    np.testing.assert_allclose(forces[::20], r["effort_samples"][0], atol=1e-4)
    assert forces.shape == (1900, r["n"])
