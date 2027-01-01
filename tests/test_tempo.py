"""Algebra, observation logic, physical scoring and coverage of the released records."""

import numpy as np
from scipy.spatial.transform import Rotation

from tempo.control import classify
from tempo.model import HALF, Curve, distance, envelope, exp, predict
from tempo.modes import integrate
from tempo.report import read, report
from tempo.solo import synthesize


def test_curve_and_balanced_word():
    B = exp([1.2, 0, 0])
    X = np.array([0, 0, 12.0])
    curve = Curve(B @ exp(-HALF * X), B @ exp(HALF * X))
    assert distance(curve.B, B) < 1e-12
    np.testing.assert_allclose(curve.u, X, atol=1e-13)
    T = exp([1.8, -0.5, 0.6])
    times = synthesize(curve, T)
    assert times and abs(sum(times)) < 1e-12 and max(map(abs, times)) <= 0.51
    P = predict([curve], [(0, t) for t in times])
    assert distance(P, T) < 1e-8


def test_witness_can_rule_out_both():
    I = np.eye(3)
    c = Curve(exp([0, 0, -0.65]), exp([0, 0, 0.65]))
    assert classify(c, I, I, HALF) == (False, True)
    assert classify(c, I, c.predict(HALF), HALF) == (True, False)
    assert classify(c, I, exp([0, 0, 0.31]), HALF) == (True, True)
    assert envelope([(0, HALF)]) < envelope([(0, 0.5)])


def test_collinear_angle_integral():
    Q, q, v = integrate(
        np.diag([0.013]),
        np.diag([0.00016]),
        np.array([[0.1], [0], [0]]),
        0,
        1.0,
        [(0.1, 1), (0.1, -1), (0.4, 0)],
    )
    assert max(abs(q)) < 1e-10 and max(abs(v)) < 1e-10
    assert Rotation.from_matrix(Q).magnitude() < 1e-10


def test_complete_protocol_and_outcome_totals():
    assert report() == read("report")
    multi = read("scores")
    assert {r["seed"] for r in multi} == {
        2420000 + n * 1000 + i for n in (4, 6, 8) for i in range(24)
    }
    for row in multi:
        for arm in ("late", "cross", "clock", "clock_pairs", "pairs", "scale", "clean"):
            r = row[arm]
            assert r["reads"] <= 4 * row["n"] - 2
            assert r["pass"] == (r["success"] and r["log"]["status"] == "arrived")
    single = read("single")
    assert [r["seed"] for r in single] == list(range(2431000, 2431048))
    for r in single:
        assert r["reads"] == len(r["moves"]) <= 13
        assert abs(sum(sum(m[2]) for m in r["moves"] if m[0] == r["live"])) < 1e-12
        assert r["pass"] == (
            r["degrees"] <= 0.25
            and r["closure"] <= 0.001
            and r["rate"] <= 0.001
            and r["log"]["status"] == "arrived"
        )
    assert [r["axis_degrees"] for r in read("twin") if not r["pass"]] == [0, 90]
