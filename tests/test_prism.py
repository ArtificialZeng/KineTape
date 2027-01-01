"""Analytic and archival checks without another physics run."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from catfall.motion import HZ
from prism.model import Family
from prism.probe import alphabet, bins, plan, thresholds, weights
from prism.report import BASE, report, rows
from prism.sensor import transmit
from spindle.policy import Wait


@pytest.mark.parametrize("near", [True, False])
def test_unlabelled_mount_recovers_the_right_code(near):
    rng = np.random.default_rng(68)
    q = rng.normal(size=(650, 5)) * 1e-5
    R = np.exp(1j * rng.normal(size=len(q)) * 1e-5)
    obs = np.column_stack((np.angle(R), q))
    w = (rng.normal(size=5) + 1j * rng.normal(size=5)) * 0.06
    d = np.array([5.0, 13.0, 27.0, 68.0, 100.0])
    x0 = 0.027
    p = 0.19 - 0.09j
    theta = 0.24
    path = np.full(5, not near)
    b = np.where(path, -x0 * d, 1) * w / p
    law = SimpleNamespace(cargo=b, added=theta * abs(p) ** 2 / x0)
    f = Family(
        SimpleNamespace(law=law),
        path,
        w,
        d,
        p if near else 0,
        0 if near else p / x0,
        0.020,
        0.031,
    )
    _, i, u = plan(np.arange(-1, 4), obs, f)
    assert i == 0
    edges = bins(f, 5)
    cut = thresholds(f, i, 5)
    for j in range(5):
        support = np.arange(5) <= j
        for index, x in enumerate((edges[1:] + edges[:-1]) / 2):
            p, theta = f.point(x)
            v = -w * (1 + d * x)
            c = complex(*rng.uniform(-0.22, 0.22, 2))
            y = R * (c + q @ (w + support * v - theta * p * b))
            a = R[1:-1].conj() * np.diff(y, n=2) * HZ**2
            z = a * np.exp(1j * rng.uniform(0.0, 2 * np.pi)) + complex(
                *rng.normal(size=2)
            )
            assert np.max(abs(z)) < 78.0
            assert abs(np.vdot(u, z)) == pytest.approx(f.ruler(i, x), abs=2e-10)
            assert transmit(z, u, cut) == index


def test_insufficient_excitation():
    with pytest.raises(Wait, match="excitation"):
        weights(np.zeros((150, 4)), 1)


@pytest.mark.parametrize("a,b", [(1.4, 6.5), (1.4 / 2.4, 6.5 / 7.5)])
def test_converse_and_construction(a, b):
    for target in (0.002, 0.020, 0.140):
        for tol in (0.001, 0.0005, 0.01):
            n = alphabet(a, b, target, tol)
            edges = np.geomspace(a, b, n + 1)
            worst = target * np.diff(edges) / (edges[1:] + edges[:-1])
            assert max(worst) <= tol + 1e-14
            if n > 1:
                assert (n - 1) * np.log((target + tol) / (target - tol)) < np.log(b / a)


def test_records():
    data = rows()
    assert len(data) == len({(r["seed"], r["layout"], r["kind"]) for r in data}) == 260
    for r in data:
        assert r["site_ref"] != r["tag"]
        for key in ("main", "short"):
            m = r[key]
            assert m["queries"] in [0, 1]
            if m["queries"]:
                assert 0 <= m["code"] < 2 ** m["bits"] and m["frames"] == 2798
                assert m["commit"] == r["inference"]["decision"] + 2800
            if m["success"]:
                assert max(m["placement"], m["final"]) <= 0.001
                assert max(m["heading"], m["turn"]) <= 0.006
                assert m["peak_drift"] <= 0.002 and m["tube"] <= 0.02
    assert json.loads(json.dumps(report(data))) == json.loads(
        (BASE / "report.json").read_text()
    )
