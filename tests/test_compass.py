"""Conditional bounds, observed decisions and frozen benchmark denominators."""

import json
from fractions import Fraction
from math import pi, sqrt

import numpy as np
import pytest

from compass.arc import estimate, minimum_arc, optimum, schedule
from compass.certificate import check
from compass.disk import enclosing, vertices
from compass.score import ROOT, load, score


def test_rational_count_and_four_heading_obstruction():
    n, r2, other = check()
    assert n == 80 and r2 == Fraction(3, 2) < other


def test_sweep_boundary():
    for angle in np.linspace(0.02, pi, 41):
        assert minimum_arc(optimum(angle)) == pytest.approx(angle, abs=1e-7)
    assert optimum(2 * pi / 3) == pytest.approx(sqrt(1.5))
    assert minimum_arc(1.1) == np.inf
    assert optimum(0) == np.inf


@pytest.mark.parametrize("faults", [0, 1, 2])
def test_five_headings_tight(faults):
    angles = np.array(schedule(faults))
    assert len(angles) == 5 * (2 * faults + 1)
    A = np.c_[np.cos(angles), np.sin(angles)]
    v = np.array([[-2 / sqrt(3), 0], [2 / sqrt(3), 0], [0, sqrt(8 / 3)]])
    h = A @ v.T
    assert np.max(np.ptp(h, axis=1)) <= 2 + 1e-12
    y = 0.5 * (h.min(axis=1) + h.max(axis=1))
    y[:faults] += 500
    c, r = estimate(y, faults)
    assert r == pytest.approx(sqrt(1.5))
    np.testing.assert_allclose(np.linalg.norm(v - c, axis=1), r)


def test_unknown_bad_reading_and_shifts():
    rng = np.random.default_rng(221)
    a = np.array(schedule(1))
    for i in range(len(a)):
        point = rng.normal(size=2)
        y = np.c_[np.cos(a), np.sin(a)] @ point + rng.uniform(-0.001, 0.001, len(a))
        y[i] += 0.5
        c, r = estimate(y, 1, 0.001)
        assert np.linalg.norm(c - point) <= r + 1e-10
        assert r <= 0.001 * sqrt(1.5) + 1e-10


def test_disconnected_sets_keep_both_components():
    A = [[1, 0], [1, 0], [0, 1], [0, 1]]
    b = [-0.04, 0.04, 0, 0]
    assert not len(vertices(A, b, [0.001] * 4, 0))
    p = vertices(A, b, [0.001] * 4, 1)
    c, r = enclosing(p)
    assert np.linalg.norm(c) < 1e-10
    assert r == pytest.approx(np.hypot(0.041, 0.001))
    assert enclosing([]) == (None, np.inf)


def test_pairing_and_refusals():
    rows = load()
    assert [r["seed"] for r in rows] == [
        112000 + 6 * i + j for i in (0, 1, 2, 3, 4, 6, 7) for j in range(6)
    ]
    table = score(rows)
    assert json.loads((ROOT / "scores.json").read_text()) == table
    for c in ("push", "bias"):
        s = table["policy"]["strict"][c]
        assert s["success"] == s["modes"]["disk"]
        assert s["disk_truth_outside"] == 0 and s["disk_strip_violations"] > 0
        assert (
            table["forced_reach"]["adaptive"][c]["success"]
            > table["policy"]["adaptive"][c]["success"]
        )
