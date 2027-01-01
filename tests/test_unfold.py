"""Independent factor families, decision branches and recorded outcomes."""

import numpy as np
import pytest

from unfold.calibration import mass
from unfold.followup import followup
from unfold.report import read, report
from unfold.witness import signal, steer


@pytest.mark.parametrize("n", [6, 8])
def test_hidden_normal_motion(n):
    # X(t) = X + tY. Rotate b with t to ensure its derivative cancels.
    rng = np.random.default_rng(10 + n)
    X = np.diag([4, 3, 2, 2, 1, 0]) @ np.linalg.qr(rng.normal(size=(n, n)))[0][:6]
    Y = rng.normal(size=X.shape)
    b = rng.normal(size=6)
    T = rng.normal(size=(6, 6))
    db = (T - T.T) @ b
    u = np.eye(n)[1]
    G = X.T @ X
    D = (X.T @ Y + Y.T @ X)[:, :, None] * u
    K = np.outer(Y.T @ b + X.T @ db, u)
    h = X.T @ b
    S, V, c, _ = signal(G, D, h, K)
    np.testing.assert_allclose(S @ u, (Y @ V).T @ (b - X @ c), atol=1e-12)
    coeff = np.linalg.norm(S @ u) ** 2 / (b @ b - h @ c)
    t = 1e-5
    actual = np.linalg.svd(X + t * Y, compute_uv=False)[-1] ** 2 / t**2
    assert actual == pytest.approx(coeff, rel=2e-4)
    if n == 6:
        for scale in (1.0, 0.021, 17.0):
            result = mass(
                scale * G, scale * D, 2 * scale * Y.T @ Y, scale * h, scale * K, u
            )
            assert result == pytest.approx(scale * (b @ b))


def test_invisible_gravity_and_immobile_direction():
    G = np.diag([1.0] * 5 + [0.0])
    D, K = np.zeros((6, 6, 6)), np.zeros((6, 6))
    h = np.eye(6)[0]
    assert np.linalg.norm(signal(G, D, h, K)[0]) == 0.0
    with pytest.raises(ValueError, match="unresolved"):
        mass(G, D, K, h, K, h)
    assert mass(G, D, 2 * (np.eye(6) - G), h, K, h) == 1.0
    with pytest.raises(ValueError, match="insufficient"):
        signal(G[:5, :5], D, h, K)
    with pytest.raises(ValueError, match="vertical"):
        steer(G, D, h * 0, K, 0)


def test_fixed_work_direction_and_shared_motion_budget():
    G = np.diag([1.0] * 5 + [0.0])
    D = np.zeros((6, 6, 6))
    D[0, 5, :] = D[5, 0, :] = [1, 3, -2, 0, 1, 4]
    h = np.eye(6)[0]
    plans, S, _ = steer(G, D, h, np.zeros((6, 6)), 0.008, np.ones(6))
    for a in plans.values():
        assert np.linalg.norm(a) == pytest.approx(0.22)
        assert h @ a == pytest.approx(0.008)
    limit = abs(S[0, 0]) * 0.008 + np.sqrt(0.22**2 - 0.008**2) * np.linalg.norm(
        S[0, 1:]
    )
    assert abs(S[0] @ plans["open"]) == pytest.approx(limit)


def test_independent_spatial_and_dynamic_inertia():
    pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from unfold.oracle import fields
    from unfold.rig import machine, metric

    r = machine(611180).r
    q = np.linspace(-0.15, 0.15, r.n)
    J, G = metric(r, q)
    m, h = fields(r, q[r.path])
    np.testing.assert_allclose(G, m, atol=1e-12)
    np.testing.assert_allclose(h, r.mass * J[2], atol=1e-12)


def test_early_decisions_cannot_consume_a_waypoint():
    pytest.importorskip("scipy")
    from types import SimpleNamespace

    from unfold.contest import Candidate, choose

    case = SimpleNamespace(last=np.arange(6))
    one = Candidate("five", None, np.zeros(6), 0.5, True)

    def blocked(_):
        pytest.fail("read after deciding")

    assert choose(case, None, [], blocked)[2]["stop"] == "unavailable"
    assert choose(case, None, [one], blocked)[2]["stop"] == "direct"
    one.surprise = 4.01
    assert not one.accepted


def test_frozen_cohorts():
    assert report(read("scores")) == read("report")
    rows = read("duel")
    assert followup(rows) == read("followup")
    for v, m in zip(rows, read("models"), strict=True):
        assert v["seed"] == m["seed"]
        assert m["frames"] == 1500 + 720 * (v["stop"] == "visit")
        assert len(m["track_mm"]) == m["frames"] // 20 + 1
        assert m["passes"] == sum(a <= 1.0 and b <= 0.5 for a, b in m["queries"])
        assert all(np.isfinite(m["model_endpoint"]))
        a = v["active"]
        assert a["pass"] == (a["accepted"] and a["forced"]["ok"] and v["pull"] is None)
        assert a["forced"]["ok"] == (
            a["forced"]["mm"] <= 1.0 and a["forced"]["deg"] <= 0.5
        )
        if v["stop"] == "direct":
            assert v["home"]["forced"] == a["forced"]


def test_ideal_mass_check_keeps_unresolved_cases():
    records = read("oracle")
    assert len(records) == 60 and sum("scan" in x for x in records) == 51
    assert max(x["scan"][-1]["relative"] for x in records if "scan" in x) < 2e-7
