import json

import numpy as np
import pytest

from overlap.fit import balance_scale, infer_scale
from overlap.policy import plane
from overlap.report import BASE, report, rows
from spindle.policy import Wait


def test_unknown_loss_is_separate_from_gauge():
    rng = np.random.default_rng(2814)
    for _ in range(120):
        d, u, v, rem = rng.uniform(0.1, 3, 4)
        pa, pb = rng.normal(size=2) + 1j * rng.normal(size=2)
        pb = pa + complex(1 + abs(pa), 0.3)
        pc = (u * pa + v * pb) / (u + v)
        a = d * u / (1 + u)
        c = d * (u + v) / (1 + u + v)
        b = d * rem / (1 + rem)
        scale = balance_scale(a, c, pa, pb, pc)
        assert scale == pytest.approx(d)
        assert b / (scale - b) / (c / (scale - c) - a / (scale - a)) == pytest.approx(
            rem / v
        )
        assert infer_scale(a, d * v / (1 + v), c) == pytest.approx(d)


def test_unidentifiable_lever_and_inconsistent_sealed_loads():
    with pytest.raises(Wait, match="lever"):
        balance_scale(0.18, 0.43, 1.0, 1.0, 1.0)
    with pytest.raises(Wait, match="incompatible"):
        infer_scale(0.18, 0.2, 0.45)


def test_plane_holds_every_load_in_the_ideal_limit():
    from types import SimpleNamespace

    rng = np.random.default_rng(123)
    for n in range(6, 10):
        z = rng.normal(size=n) + 1j * rng.normal(size=n)
        l = rng.normal(size=n) + 1j * rng.normal(size=n)
        W = rng.normal(size=(n, n))
        S = W - W.T
        P = plane(SimpleNamespace(cargo=z, lin=l, z=1j * S))
        np.testing.assert_allclose(P.T @ P, np.eye(2), atol=1e-10)
        for _ in range(10):
            q, v = (P @ rng.normal(size=(2, 2))).T
            # Columns of the planned plane, arbitrary phase and payload.
            p = complex(*rng.normal(size=2))
            g = rng.uniform(0.1, 1)
            angular = (l + g * p.conjugate() * z).imag + q @ (
                S + g * np.outer(z.conj(), z).imag
            )
            assert abs(angular @ v) < 1e-10 and abs(z @ v) < 1e-10


def test_scored_trials():
    data = rows()
    assert len({(r["seed"], r["layout"], r["kind"]) for r in data}) == 292
    for r in data:
        a = r["active"]
        if "release" in a:
            assert (a["grasp"] < a["release"]) == a["need"]
        if a["success"]:
            assert max(a["final"], a["placement"]) <= 0.001
            assert max(a["turn"], a["heading"]) <= 0.006
            assert a["peak_drift"] <= 0.002 and a["tube"] <= 0.02
    assert json.loads(json.dumps(report(data))) == json.loads(
        (BASE / "report.json").read_text()
    )
