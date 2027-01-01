"""Independent checks of the conservation identity, action and scoring."""

import json
from pathlib import Path

import numpy as np

from orbital.contrast import summarize
from orbital.direction import pair
from orbital.inverse import avg, demean
from orbital.policy import decide, pulse
from orbital.report import report
from weave.identify import skew

HERE = Path(__file__).parents[1] / "orbital"


def test_recover_unknown_motion_with_unknown_constant_momentum():
    rng = np.random.default_rng(942)
    t = np.arange(1300)[:, None] * 0.002
    theta = 0.214
    c = rng.normal(0, 0.1, 3)
    w = rng.normal(0, 0.03, 3)
    B0 = rng.normal(0, 0.2, 3)
    rates = np.array([3.0, 7.0, 11.0])
    B = B0 + 0.032 * (1 - np.cos(t * rates))
    dB = 0.032 * rates * np.sin(t * rates)
    a = theta * B0
    beta = np.cross(w, c + a)
    V0 = rng.normal(0, 0.005, 3)
    y = V0 * t + (1 - theta) * (B - B0)
    vb = V0 - beta
    Y = theta * B - a - t * beta
    v = theta * dB - beta
    H = rng.normal(0, 0.03, 3) - theta * np.cross(B, dB)
    Z = t * v - Y
    A = demean(np.column_stack([avg(H), avg(-skew(v) - skew(Z) @ skew(w))]))
    rhs = demean(avg(-np.cross(Y, v) + np.cross(Z, np.cross(w, c))))
    x = np.linalg.lstsq(A, rhs.ravel(), rcond=None)[0]
    np.testing.assert_allclose(x, np.r_[theta, a], atol=1.0e-12)
    estimate = t * vb + (t * np.cross(w, c + x[1:]) + (1 - x[0]) * Y) / x[0]
    np.testing.assert_allclose(estimate, y, atol=1.0e-12)


def test_radial_null_and_transverse_observation():
    v = np.array([[-1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])

    def gram(x):
        s = skew(x).reshape(-1, 3)
        return s.T @ s

    assert np.linalg.matrix_rank(gram(v)) == 2
    assert gram(v)[0, 0] == 0
    assert np.min(np.linalg.eigvalsh(gram(np.vstack([v, v[:, [1, 0, 2]]])))) > 0


def test_equal_norm_equal_gain():
    rng = np.random.default_rng(190)
    for _ in range(12):
        J = rng.normal(size=(3, 6))
        b = rng.normal(size=3)
        u = pair(J, b)
        np.testing.assert_allclose(np.linalg.norm(u, axis=1), 1.0, atol=1.0e-12)
        along, across = u @ J.T
        np.testing.assert_allclose(np.cross(along, b), 0.0, atol=1.0e-12)
        np.testing.assert_allclose(across @ b, 0.0, atol=1.0e-12)
        np.testing.assert_allclose(
            np.linalg.norm(along), np.linalg.norm(across), atol=1.0e-12
        )
        a, r = [pulse(J, 1, 555, name) for name in ("aimed", "random")]
        np.testing.assert_allclose(
            np.linalg.norm(a, axis=1), np.linalg.norm(r, axis=1), atol=1.0e-12
        )


def test_gate_can_reject_a_good_point_forecast():
    info = {"ratio": 2.0, "sensitivity": 0.002}
    z = np.zeros(3)
    assert decide(z[None], z, z, info, True)[1:] == (True, False)
    info["sensitivity"] = 0.0001
    assert decide(z[None], z, z, info, False)[1:] == (True, False)
    assert decide(z[None], z, z, info, True)[1:] == (True, True)


def test_evidence_keeps_all_failures():
    scores = json.loads((HERE / "scores.json").read_text())
    data = json.loads((HERE / "direction.json").read_text())
    assert len({v["seed"] for v in scores + data}) == 336
    bad = next(v for v in scores if v["seed"] == 2371039)
    assert all(bad[a]["state"] == "range" for a in ("aimed", "random", "direct"))
    summary = report(scores)
    assert [summary["tip"][k]["hit"] for k in ("aimed", "random", "direct")] == [
        89,
        102,
        27,
    ]
    result = summarize(data)
    assert result["paired"] == 96 and result["radial_mm"]["wins"] == 91
    assert result["max_gain_difference_mm"] < 1.0e-9
