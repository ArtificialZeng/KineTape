import json
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from regrasp.export import model
from regrasp.fit import contrast
from regrasp.forecast import simulate
from regrasp.plant import Pair
from regrasp.report import BASE, forecast, report, rows, win
from regrasp.world import Body
from spindle.policy import Wait, ancestry


def test_handoff_identity_for_every_receiving_link():
    rng = np.random.default_rng(17824)
    for n in range(3, 11):
        parent = np.array([rng.integers(-1, i) for i in range(n)])
        P = ancestry(parent)
        mass = rng.uniform(0.1, 1.0, n + 1)
        F = P.T @ mass[:-1] / mass.sum()
        v = rng.normal(size=n) + 1j * rng.normal(size=n)
        z = -v * F
        p = 0.34 - 0.1j
        theta = rng.uniform(0.1, 0.55)
        x = rng.uniform(0.01, 0.1)
        rate = theta / x
        q = rng.normal(size=n)
        empty = F * (1 - F) * abs(v) ** 2 / x
        Z = rate * np.outer(z.conj(), z)
        L = rate * p.conjugate() * z
        for j in range(-1, n):
            path = P[j] if j >= 0 else np.zeros(n, bool)
            new = z + path * v
            arm = p + (z - new) @ q
            Z2 = rate * np.outer(new.conj(), new)
            L2 = rate * arm.conjugate() * new
            C = contrast(Z, L, Z2, L2, q)
            s = Z.diagonal().real / empty
            np.testing.assert_allclose(C, np.where(path, -theta / s, 1.0), atol=1e-12)
            assert np.array_equal(C.real < 0, path)
            np.testing.assert_allclose(-s[path] * C[path], theta, atol=1e-12)


def test_impact_keeps_pose_and_total_momentum_while_moving():
    m = Pair(1888, "heavy", 1, "near", "far")
    m.latch()
    d = m.devices[1][1]
    d.qvel[:] = np.random.default_rng(124).normal(size=len(d.qvel))
    m.grip()
    a = m.exchange_log
    assert a["loss"] > 0 and a["speed"] > 0.01
    assert a["pose_gap"] < 1e-12 and a["momentum"] < 1e-12


def test_compilation_and_input_delay():
    p = rows()[0]["policy"]
    b = Body.read(p)
    xml = model(b, 3, 2.0)
    assert xml == (BASE / "example.xml").read_text().strip()
    assert len(ET.fromstring(xml).findall(".//motor")) == len(b.m) - 1
    j = int(np.argmax(b.delay))
    u = np.zeros((25, len(b.v)))
    u[:, j] = 0.4
    y = simulate(xml, u)
    assert b.delay[j] > 0 and np.max(abs(y[: b.delay[j]])) < 1.0e-12
    assert np.max(abs(y[b.delay[j]])) > 1.0e-8
    b.m[0] *= -1
    with pytest.raises(Wait, match="mass"):
        model(b, 3, 1.0)


def test_trial_denominators_and_unseen_sites():
    data = rows()
    assert len({(r["group"], r["seed"], r["kind"], r["layout"]) for r in data}) == 508
    assert sum(len(r.get("unseen", [])) for r in data) == 2681
    saved = json.loads((BASE / "report.json").read_text())
    other = json.loads((BASE / "forecast.json").read_text())
    computed = report(data)
    computed["forecast"] = forecast(other)
    assert json.loads(json.dumps(computed)) == saved
    it = iter(other)
    for r in data:
        p = r["policy"]
        if r["group"] == "same":
            assert "commit" not in p and r["score"]["reason"] == "same grip"
        if "unseen" in r:
            used = {r["other_ref"]} if "loss" in r["exchange"] else set()
            choices = {t["site"] for t in r["unseen"]}
            assert choices == set(range(r["n"])) - used
            if r["group"] in ("regular", "stress"):
                a = next(it)
                assert a["site"] in choices and a["factor"] in (0.5, 2.0)
                assert all(a[k] == r[k] for k in ("group", "seed", "layout", "kind"))
                if "commit" not in p or min(p["mass"]) <= 0:
                    assert not win(a, "predicted")
        if p.get("other") is not None:
            assert p["commit"] > p["transfer"] > r["event_ref"]
            assert p["checks"][-1]["ratio"] < 0.45
            assert p["checks"][-1]["delta"] < 0.004
    assert next(it, None) is None


def test_spatial_metric_results_and_axis_ablation():
    cases = json.loads((BASE / "spatial.json").read_text())
    assert len(cases) == 384 and len({c["seed"] for c in cases}) == 128
    raw = []
    for r in cases:
        assert r["path"] == [a[0] for a in r["fit"]]
        for i, est, other in r["fit"]:
            assert abs(est - r["theta"]) < 4e-12
            if i in r["hinges"]:
                raw.append(abs(other - r["theta"]))
    assert len(raw) == 363 and np.median(raw) > 0.019
