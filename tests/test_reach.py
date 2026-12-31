"""Minimax design, causal decisions and the frozen one-point experiment."""

import json
from itertools import islice

import numpy as np
import pytest

from reach.certificate import verify
from reach.flow import reach
from reach.score import ROOT, load, report
from reach.yaw import command, enclosing, first_guaranteed, inverse, minimum_path, twins


def test_five_point_rational_example():
    assert verify()


@pytest.mark.parametrize(
    "x",
    [
        [1, 1, 1],
        [2j, -4j, 1j + 1],
        [0, 2, 1 + 2j],
        np.exp(2j * np.pi * np.arange(9) / 9),
        [0.0, 1.0, 2.0, 3.0, 4.0],
    ],
)
def test_support_and_twins(x):
    x = np.asarray(x, complex)
    disk = enclosing(x)
    chosen = x[list(disk.support)]
    assert len(chosen) <= 3
    assert np.sum(disk.weights) == pytest.approx(1)
    assert chosen @ disk.weights == pytest.approx(disk.center, abs=1.0e-12)
    assert np.max(abs(x - disk.center)) <= disk.radius + 1.0e-12
    np.testing.assert_allclose(abs(chosen - disk.center), disk.radius, atol=1e-12)
    target = 3 + 4j
    for err in [0.1, 1.0, 3.0]:
        obs, worlds = twins(x, err)
        u, risk, _ = command(x, obs, target, err)
        for gain, b in worlds:
            assert np.max(abs(gain * x + b - obs)) <= err + 1.0e-12
            assert abs(gain * u - target) == pytest.approx(risk)
        left, right = [target / gain for gain, _ in worlds]
        assert abs(left - right) == pytest.approx(2 * risk)


def test_unknown_scale_offset_and_arbitrary_bounded_errors():
    x = np.array([1, -1j, 2j, -0.8 + 0.1j])
    rng = np.random.default_rng(509)
    for _ in range(40):
        z = rng.uniform(0.4, 4) * np.exp(2j * np.pi * rng.random())
        y = z * x + 30 - 2j + 0.215 * np.exp(2j * np.pi * rng.random(len(x)))
        u, r, _ = command(x, y, 4j, 0.215, floor=0.4)
        assert abs(u) <= 10.0000001
        assert abs(z * u - 4j) <= r + 1.0e-12
        # An unbounded gain is allowed above the floor.
        assert abs(1.0e6 * inverse(1.0e6 + 0.1, 0.1, 4j) - 4j) < 1.0e-6


def test_design_stop_is_causal_and_path_cost_is_sharp():
    def guarded():
        yield 0j
        yield 16j
        raise AssertionError("lookahead")

    answer = first_guaranteed(guarded(), islice([0j, 16j, 22j], 3), 0.5, 5, 80)
    assert answer[0] == 2 and answer[2] == pytest.approx(5.0)
    assert minimum_path(30, 80, 5, 0.5, bias=False) == pytest.approx(34.0)
    assert minimum_path(30, 80, 5, 0.5) == pytest.approx(np.sqrt(1924))
    assert first_guaranteed([0j] * 12, [2j] * 12, 0.5, 5, 80) is None


def test_first_waypoint_responds_to_task_without_a_measured_jacobian():
    for n in (6, 7):
        q = np.zeros((1, n))
        p = np.zeros((1, 3))
        g = np.array([0.0, 0.0, 0.03])
        a = reach(q, p, g, g + [0.08, 0, 0], 0)
        b = reach(q, p, -g, -g + [0.08, 0, 0], 0)
        assert np.linalg.norm(a - b) > 0.05


def test_primary_archive():
    rows = load()
    assert len(rows) == 28
    assert report(rows) == json.loads((ROOT / "scores.json").read_text())
    for row in rows:
        d = row["direct"]
        assert row["wave"]["ticks"] == row["greedy"]["ticks"] == d["ticks"]
        assert not any(h["ready"] for h in d["attempts"][:-1])
        assert d["ready"] == d["attempts"][-1]["ready"]
        assert d["first_delta"] > 0 and row["wave"]["first_delta"] == 0
        assert d["forced"] == row["wave"]["forced"]
        assert d["policy"] == (d["forced"] and d["ready"])
