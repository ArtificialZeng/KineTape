import json
from math import pi, radians
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from budget import example
from budget.bear import observe
from budget.geometry import curve, decide, trajectory


def test_cap_changes_information_needed_at_fixed_task():
    d = decide(radians(30), radians(90), 0.01, 2)
    assert d.measure_again
    assert np.degrees(d.axial_travel) == pytest.approx(210 / 11)
    assert d.peak_moment_floor == pytest.approx(0.00333199220835281)
    assert not decide(d.angle, d.common_length, 0.01, 2).measure_again
    assert not decide(0, 0, 1, 1).measure_again
    with pytest.raises(ValueError):
        decide(pi, pi / 2, 1, 1)


def test_witness_integral_and_independent_rotation_differences():
    n = np.array([2.0, -1.0, 2.0]) / 3
    phase = np.linspace(0, 1, 501)
    for angle in (0.002, 0.8, pi):
        longest = np.sqrt(angle * (4 * pi - angle))
        for cap in (angle, 0.5 * (angle + longest), longest, 2 * longest):
            d = decide(angle, cap, 0.01, 1.0)
            R, w, _a = curve(d, n, phase)
            np.testing.assert_allclose(R[0], np.eye(3), atol=1e-14)
            np.testing.assert_allclose(
                R[-1], Rotation.from_rotvec(angle * n).as_matrix(), atol=1e-14
            )
            np.testing.assert_allclose(w @ n, d.axial_travel, atol=1e-14)
            np.testing.assert_allclose(
                np.linalg.norm(w, axis=1), min(cap, longest), atol=1e-14
            )
            # Differentiate matrices evaluated independently of the rate formula.
            s = 0.41
            h = 1e-6
            poses, speeds, dw = curve(d, n, [s - h, s, s + h])
            num = Rotation.from_matrix(poses[0].T @ poses[2]).as_rotvec() / (2 * h)
            np.testing.assert_allclose(num, speeds[1], atol=1e-8)
            np.testing.assert_allclose(
                (speeds[2] - speeds[0]) / (2 * h), dw[1], atol=1e-8
            )
            _, V, A = trajectory(d, n, phase)
            np.testing.assert_allclose(V[[0, -1]], 0, atol=1e-14)
            integrated = d.radius * np.trapezoid(abs(V @ n), phase)
            assert integrated == pytest.approx(d.integrated_momentum_radius, abs=1e-10)
            radius = d.radius * np.linalg.norm(
                np.outer(A @ n, n) + (V @ n)[:, None] * np.cross(V, n), axis=1
            )
            assert max(radius) + 1e-12 >= d.peak_moment_floor
            if not d.measure_again:
                assert max(radius) < 1e-13


def test_shared_observation_fails_without_rank_or_excitation():
    with pytest.raises(ValueError, match="separate"):
        observe([np.eye(6)] * 2, np.eye(6), np.zeros(6), np.zeros((2, 3)), None)
    with pytest.raises(ValueError, match="parallel"):
        observe(
            [np.eye(6)],
            np.eye(6),
            np.zeros(6),
            np.eye(3)[2:],
            lambda: (np.zeros(6), np.eye(6)[5]),
        )


def test_archived_witnesses_separate_prediction_from_action():
    rows = json.loads(Path(example.__file__).with_name("example.json").read_text())[
        "witnesses"
    ]
    assert [r["loads"] for r in rows] == [1, 2, 4, 8]
    for r in rows:
        assert r["ports"] == 6 * r["loads"] + 1
        assert r["queries"] == 2
        assert r["outside_plane_effort_difference"] > 0.01
        assert max(r["max_abs_residuals"].values()) < 1e-10
