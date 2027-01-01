"""Independent checks of the signal, sharp contrast and experiment records."""

import json

import numpy as np
import pytest

from echo.report import HERE, NAMES, report


@pytest.mark.parametrize("L,eps", [(0.0, 0.0), (0.6, 0.05), (1.4, 0.12), (10.0, 0.2)])
def test_distance_and_constructive_pair_against_lp(L, eps):
    pytest.importorskip("scipy")
    from scipy.optimize import linprog
    from scipy.spatial.distance import cdist

    from echo.separation import distance

    x = np.array([[0.1, 0], [0.2, 0.01], [0.3, 0.9], [0.1, 0], [0.25, 0.07]])
    b = np.array([0.0, 0.0, 0.0, 0.25, -1.5])
    d, (f, g), (i, j) = distance(x, b, L, eps)
    n = len(b)
    dx = cdist(x, x)
    for y in (f, g):
        assert (abs(y[None, :] - y[:, None]) <= L * dx + 1e-12).all()
    assert d == pytest.approx(max(0, max(abs(b + f - g)) - 2 * eps))
    assert d == pytest.approx(
        max(0.0, (abs(b[i] - b[j]) - 2 * L * dx[i, j]) / 2 - 2 * eps)
    )
    # LP has two independent vectors of nuisance samples and a sup-distance variable.
    eye = np.eye(2 * n + 1)
    rows = []
    rhs = []
    for k in range(n):
        for sign in (1.0, -1.0):
            rows.append(sign * (eye[k] - eye[k + n]) - eye[-1])
            rhs.append(2 * eps - sign * b[k])
        for j in range(n):
            for start in (0, n):
                rows.append(eye[start + k] - eye[start + j])
                rhs.append(L * dx[k, j])
    result = linprog(eye[-1], rows, rhs, bounds=[(None, None)] * (2 * n) + [(0, None)])
    assert result.success and d == pytest.approx(result.fun)


def test_finite_wrench_against_full_inverse_and_local_jet():
    mj = pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from scipy.spatial.transform import Rotation

    from echo.fit import design
    from echo.force import jets, pack, wrench
    from plumb.algebra import Frame
    from plumb.rig import Machine

    r = Machine(69104, 8)
    o = r.path
    U = Rotation.from_quat(np.roll(r.full.body_iquat[r.cargo], -1)).as_matrix()
    I = U @ np.diag(r.full.body_inertia[r.cargo]) @ U.T
    f = Frame(
        r.W[o],
        r.V[o] + np.cross(r.W[o], r.home),
        np.array([0, 0, 1]),
        I,
        r.mass,
        o,
        3,
        3,
        None,
        None,
    )
    x = pack(f)
    q, v, a = np.random.default_rng(19).normal(0, 0.35, (3, 12, len(o)))
    a *= 50

    def inverse(model, q, v, a):
        d = mj.MjData(model)
        J = r.map[:, o]
        d.qpos[:] = J @ q
        d.qvel[:] = J @ v
        d.qacc[:] = J @ a
        mj.mj_inverse(model, d)
        return J.T @ d.qfrc_inverse

    y = np.array(
        [inverse(r.full, *p) - inverse(r.empty, *p) for p in zip(q, v, a, strict=True)]
    )
    np.testing.assert_allclose(wrench(x, q, v, a), y, atol=1e-10, rtol=0)
    home = np.zeros_like(q)
    np.testing.assert_allclose(
        design(home, v, a) @ jets(x[None], len(o))[0], wrench(x, home, v, a), atol=1e-10
    )


def test_compensated_command_reproduces_the_transition_under_unknown_coupled_effort():
    mj = pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from echo.rig import Machine

    trial = Machine(69104, 8, "load", 0.15, True)
    loaded = trial.fork()
    loaded.drive.couple()
    J = trial.r.map

    def inv(model, q, v, a):
        d = mj.MjData(model)
        d.qpos[:] = J @ q
        d.qvel[:] = J @ v
        d.qacc[:] = J @ a
        mj.mj_inverse(model, d)
        return J.T @ d.qfrc_inverse

    for u in np.random.default_rng(71).normal(0, 0.006, (28, trial.r.n)):
        q, v, _ = trial.step(u)
        a = (trial.drive.v - v) * 1000
        diff = inv(trial.r.full, q, v, a) - inv(trial.r.empty, q, v, a)
        loaded.step(u + diff / loaded.kp)
        np.testing.assert_allclose(loaded.drive.v, trial.drive.v, atol=1e-11, rtol=0)
        np.testing.assert_allclose(loaded.drive.q, trial.drive.q, atol=1e-12, rtol=0)


def test_frozen_rows_and_development_separation():
    rows = json.loads((HERE / "scores.json").read_text())
    assert report(rows) == json.loads((HERE / "report.json").read_text())
    assert len(rows) == len({r["name"] for r in rows}) == 88
    assert len({r["seed"] for r in rows[:80]}) == 80
    assert {r["seed"] for r in rows[80:]} == {1571753, 1572364, 1590703, 1590715}
    assert len(json.loads((HERE / "traces.json").read_text())) == len(rows)
    for r in rows:
        assert r["prefix"] < 0.045
        for key in NAMES:
            w = r[key]
            assert w["pass"] == (
                w["physical"] and w["status"] == "sent" and r["pull"] is None
            )
            if "tube" in w and w["physical"]:
                assert w["tube"] <= 0.0004 and w["mm"] <= 1 and w["deg"] <= 0.5
    old = json.loads((HERE.parent / "crossdrive" / "scores.json").read_text())
    failures = {
        (r["seed"], i)
        for r in old
        for i, key in enumerate(("slow", "fast"))
        if r[key]["active"]["sent"] and not r[key]["active"]["pass"]
    }
    assert failures == {(r["seed"], r["index"]) for r in rows[80:]}
    post = json.loads((HERE / "basis.json").read_text())
    assert {v["name"] for v in post} == {
        r["name"] for r in rows if r["family"] == "coupled"
    }
