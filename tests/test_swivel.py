"""Analytic design, impossibility boundary and frozen intervention outcomes."""

import json

import numpy as np
import pytest
from scipy.optimize import LinearConstraint, minimize

from swivel.design import (
    EPS,
    GAP,
    HIGH,
    LOW,
    code,
    common,
    decision,
    next_motion,
    posterior,
)
from swivel.score import ROOT, load, score


def test_exact_projection_against_independent_qp():
    for n, lo, hi in [
        (3, 0.65, 1.2),
        (6, 0.67, 0.77),
        (5, 0.85, 0.85),
        (4, 0.96, 1.16),
    ]:
        for center in (-0.4, 0.0, 0.15, 0.4):
            z = code(n, lo, hi, center)
            eye = np.eye(n)
            A = np.vstack(
                [v * eye[1:] - u * eye[:-1] for u in (lo, hi) for v in (lo, hi)]
            )
            sol = minimize(
                lambda x, center=center: np.sum((x - center) ** 2),
                np.zeros(n),
                method="SLSQP",
                constraints=LinearConstraint(A, GAP, np.inf),
                options={"ftol": 1.0e-12},
            )
            assert sol.success
            np.testing.assert_allclose(z, sol.x, atol=1.0e-6)
            hi_band = np.maximum(lo * z, hi * z)
            lo_band = np.minimum(lo * z, hi * z)
            np.testing.assert_allclose(lo_band[1:] - hi_band[:-1], GAP, atol=1.0e-12)


def test_port_and_sign_at_both_measurement_extremes():
    for turn in (0.38, -0.62):
        for sign in (-1, 1):
            for g in (LOW, 0.91, HIGH):
                for err in (-EPS + 1.0e-10, EPS - 1.0e-10):
                    a = common(turn)
                    first = [(np.full(6, a), a * sign * g + err)]
                    assert len(posterior(6, first)) == 6
                    for method in ["fixed", "active"]:
                        z = next_motion(6, turn, first, method)
                        for j in range(6):
                            for e in (-EPS + 1.0e-10, EPS - 1.0e-10):
                                hist = [*first, (z, g * sign * z[j] + e)]
                                x, i, estimate, r = decision(6, turn, hist)
                                assert i == j and estimate * sign > 0
                                assert abs(x[i] * g * sign - turn) <= r + 1.0e-12


def test_conflict_and_common_command():
    x = np.full(4, 0.35)
    with pytest.raises(ValueError, match="inconsistent"):
        decision(4, 0.5, [(x, 0.31), (x, -0.31)])
    with pytest.raises(ValueError, match="ambiguous"):
        decision(4, 0.5, [(x, 0.31)])


def test_six_worlds():
    t = json.loads((ROOT / "twins.json").read_text())
    assert t["equal"] and t["empty_ticks"] > 0
    assert sorted(w["output"] for w in t["worlds"]) == t["ports"]
    for w in t["worlds"]:
        b = w["branches"]["active"]
        assert len(w["readings"][0]["fits"]) == len(t["ports"])
        assert b["drive"] == w["output"] and b["yaw_error"] <= 0.030
        assert abs(b["gain"] / w["ratio"] - 1) <= 0.05


def test_all_frozen_attempts():
    data = load()
    assert [d["seed"] for d in data] == [
        115000 + 5 * i + j for i in (0, 1, 2, 3, 4, 6, 7) for j in range(5)
    ]
    s = score(data)
    assert s == json.loads((ROOT / "scores.json").read_text())
    for d, r in zip(data, s["results"], strict=True):
        if not d["branches"]:
            assert r["failure"]
            continue
        b = d["branches"]["active"]
        assert len(b["trace"]) == 191
        assert len(b["readings"]) == 1 + int(b["extra"])
        assert r["active"]["success"] or r["active"]["violation"]
    assert s["active"]["success"] < s["common"] < s["n"]
