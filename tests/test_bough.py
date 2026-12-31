"""One-way strokes, hidden ancestry and structural task selection."""

import json
from fractions import Fraction
from itertools import combinations

import numpy as np
import pytest

from bough.bounds import certificate, minimum_variation, threshold_arc
from bough.cut import ALLOW, BUDGET
from bough.score import ROOT, load, score
from bough.stroke import ancestry, close, parent, strokes


def test_ordinary_sample_identity():
    assert certificate() == Fraction(268435456, 9765625)


def test_strict_threshold():
    limit = threshold_arc(0.02, 0.0001)
    assert minimum_variation(0.02, limit) == pytest.approx(0.0004)
    assert threshold_arc(0.004, 0.001) == np.inf


def test_orientation_even_with_gravity_damping_and_signs():
    # Scalar 2R planar cross term in reversed port order plus a separate axis.
    def sensor(q, v, a, t):
        M = np.diag([1.0, 3.0, 2.0])
        M[0, 1] = M[1, 0] = 0.2 + 0.1 * np.cos(q[0])
        M[1, 1] += 0.2 * np.cos(q[0])
        C = (
            np.array([v[1] ** 2, -(v[0] ** 2) - 2 * v[0] * v[1], 0])
            * 0.1
            * np.sin(q[0])
        )
        u = M @ a + C + 2 * q + v + np.cos(q)
        return u, np.zeros(3)

    r, q, t = strokes(3, np.zeros(3), sensor)
    D, S, _ = ancestry(r)
    assert S[1, 0] and not S[0, 2]
    assert D[1, 0] and not D[0, 1]
    np.testing.assert_array_equal(parent(close(D)), [1, -1, -1])
    assert np.all(abs(q) > 0) and t > 0


def test_no_orientation_from_constant_response_with_bounded_noise():
    r = [
        (
            None,
            None,
            np.array([[1.0, 0.5], [0.99999, 0.49999], [1.0, 0.5], [1.0, 0.50001]]),
        ),
        (None, None, np.tile([0.5, 1.0], (4, 1))),
    ]
    D, S, _ = ancestry(r)
    assert not D.any() and S.all()


def test_count_optimum_by_exhaustion():
    for d in load():
        if not d["sufficient"]:
            assert max(d["sigma"]) * ALLOW < BUDGET
            continue
        sizes = []
        for n in range(len(d["off"]) + 1):
            for group in combinations(d["depth"], n):
                depth = max(group, default=0)
                if depth < len(d["sigma"]) and d["sigma"][depth] * ALLOW >= BUDGET:
                    sizes.append(n)
        assert max(sizes) == len(d["active"]) == len(d["weak"]) == len(d["shuffle"])


def test_all_frozen_records_and_diagnostics():
    ds = load()
    assert [r["seed"] for r in ds] == [
        113000 + 5 * i + j for i in (0, 1, 2, 3, 4, 6, 7) for j in range(5)
    ]
    s = score(ds)
    assert json.loads((ROOT / "scores.json").read_text()) == s
    assert s["tree"] < s["depth"]
    assert s["policy"]["cut"]["within_effort_budget"] < s["policy"]["cut"]["joint"]
    assert s["policy"]["quiet"]["joint"] == 0
    extra = json.loads((ROOT / "interior.json").read_text())
    assert [r["seed"] for r in extra] == [r["seed"] for r in ds]
    assert sum(r["direct"] for r in extra) < s["direct"]
