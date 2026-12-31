"""Check the static observation, minimax radius and the public experiment ledger."""

import itertools
import json
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.optimize import minimize

from fulcrum.design import ETA, TARGET, ZETA, allowance, decide, tilt
from fulcrum.motion import WIDTH, measure
from fulcrum.score import ROOT, covered, load, score


def test_static_bias_cancels_and_lever_is_optimal():
    first = SimpleNamespace(local=np.array([0.063, -0.041]), mass=0.76)
    up = tilt(first, 0.55, True)
    r = first.local
    assert abs(up @ r) < 1.0e-14
    tau = 9.81 * first.mass * np.linalg.norm(r) * np.linalg.norm(up)
    gains = np.array([-0.85, 0.0, 0.97])
    offset = np.array([0.05, -0.03, 0.01])
    body = SimpleNamespace(
        forward=lambda q: (None, [np.array([[0, 0, 0], [0, 0, 0], [*q, 1.0]])])
    )

    def window(sign):
        return np.tile(np.r_[sign * up, 0, 0, 0], (WIDTH, 1)), np.tile(
            np.r_[0, 0, offset + sign * tau * gains], (WIDTH, 1)
        )

    scale, y = measure(body, first, [0, 1], [2, 3, 4], window(-1), window(1))
    np.testing.assert_allclose(scale, 2 * tau)
    np.testing.assert_allclose(y / scale, gains, atol=1.0e-14)


@pytest.mark.parametrize("turn", [0.53, -0.53])
@pytest.mark.parametrize("factor", [1.002, 1.07, 2.5])
def test_optimal_direction_and_worst_case_corners(turn, factor):
    lam = allowance(turn)
    s = -factor * ETA / lam
    y = s * np.array([1.0, -0.93, 0.78, 0.0])
    d = decide(s, y, turn)
    x = d["command"]
    p = abs(x[:3]) / np.linalg.norm(x)
    c = abs(y[:3])
    optimal = minimize(
        lambda z: -z @ c / c.max(),
        [1.0, 0.0, 0.0],
        method="SLSQP",
        bounds=[(0, 1)] * 3,
        constraints=[
            {"type": "ineq", "fun": lambda z: 1 - z @ z},
            {"type": "ineq", "fun": lambda z: (lam * c / ETA - 1) @ z},
        ],
        options={"ftol": 1.0e-11},
    )
    assert optimal.success
    assert abs(optimal.x @ c - p @ c) < 1.0e-8
    errors = []
    for scale in (s * (1 - ZETA), s * (1 + ZETA)):
        for e in itertools.product((-ETA, ETA), repeat=3):
            errors.append((y[:3] - e) @ x[:3] / scale - turn)
    np.testing.assert_allclose(
        [min(errors), max(errors)], [-d["radius"], d["radius"]], atol=1.0e-12
    )
    assert x[3] == 0 and d["radius"] <= TARGET + 1.0e-12


def test_missing_signal_shared_scale_and_incompatible_signals():
    assert decide(0.0, np.zeros(3), 0.5)["reason"] == "support unresolved"
    assert (
        decide(0.01, np.array([0.01, 0.0, -0.009]), 0.5)["reason"] == "angle unresolved"
    )
    # Both fit separately but require different common lever scales.
    assert covered({"scale": 0.1, "y": [0.1015]}, [1.0])
    assert covered({"scale": 0.1, "y": [0.0985]}, [1.0])
    assert not covered({"scale": 0.1, "y": [0.1015, 0.0985]}, [1.0, 1.0])


def test_public_ledger():
    ds = load()
    assert [d["seed"] for d in ds] == [
        116000 + 5 * i + j for i in (0, 1, 2, 3, 4, 6, 7) for j in range(5)
    ]
    assert score(ds) == json.loads((ROOT / "scores.json").read_text())
    for d in ds:
        j = d["output"]
        crossed = set()
        while j not in d["path"]:
            assert j >= 0 and j not in crossed
            crossed.add(j)
            j = d["truth"][j]
        assert crossed == set(np.flatnonzero(d["transmission"]))
        for name in ("aligned", "fixed"):
            for t in d["branches"].get(name, {}).get("reads", []):
                result = decide(t["scale"], np.array(t["y"]), d["turn"])
                if "command" in t:
                    np.testing.assert_allclose(result["command"], t["command"])
                else:
                    assert result["reason"] == t["reason"]
