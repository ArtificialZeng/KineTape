"""Independent checks of the static counterexample, tared geometry and stopping bounds."""

import json
from pathlib import Path

import numpy as np
import pytest

from tare.report import report

ROOT = Path(__file__).resolve().parents[1] / "tare"


def test_same_static_effort_and_different_inertia():
    mj = pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from tare.world import Stream, force

    s = Stream(231, 8, "pull")
    r = s.r
    for q in np.random.default_rng(3).uniform(-0.45, 0.45, (8, r.n)):

        def at_rest(m, q=q):
            d = mj.MjData(m)
            d.qpos[:] = r.map @ q
            mj.mj_forward(m, d)
            M = np.empty((m.nv, m.nv))
            mj.mj_fullM(m, d, M)
            return r.map.T @ d.qfrc_bias, r.map.T @ M @ r.map

        u, G = at_rest(r.full)
        v, H = at_rest(r.empty)
        np.testing.assert_allclose(u - v, force(r, q, s.extra), atol=1.0e-11)
        assert np.linalg.matrix_rank(G - H, tol=1.0e-8) == 6


def test_blind_scale_from_finite_differences():
    # The sensor can add unrelated constants to the pre and post torques.
    pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from tare.recover import translation_scale
    from tare.world import Stream, force

    s = Stream(151, 8, "load")
    r = s.r
    a = r.path

    def read(q):
        return (force(r, q, s.extra) - r.offset + 1.23)[a] / 9.81

    K = np.stack([(read(x) - read(-x)) / 2.0e-5 for x in np.eye(r.n)[a] * 1.0e-5])
    w = r.W[a]
    p = r.V[a] + np.cross(w, r.home)
    b, rank, _ = translation_scale(w, np.sqrt(r.mass) * p, K)
    assert rank == 3
    np.testing.assert_allclose(b, [0.0, 0.0, np.sqrt(r.mass)], atol=1.0e-8)


def test_full_rank_does_not_ensure_tared_identification():
    pytest.importorskip("scipy")
    from tare.recover import translation_scale

    # Three translating stages followed by a spherical wrist at the load center.
    p, w = np.eye(6)[:, :3], np.eye(6)[:, 3:]
    _, rank, _ = translation_scale(w, p, np.zeros((6, 6)))
    assert rank == 0
    assert np.linalg.matrix_rank(p @ p.T + w @ w.T) == 6


def test_constant_effort_invariance():
    pytest.importorskip("scipy")
    from tare.coeff import fit

    rng = np.random.default_rng(68)
    data = rng.normal(size=(500, 3, 6))
    a = fit(data)
    data[:, 2] += rng.normal(size=6) * 10
    b = fit(data)
    assert np.linalg.norm(a.static - b.static) > 1
    for name in ("mass", "stiffness", "derivative"):
        np.testing.assert_allclose(getattr(a, name), getattr(b, name), atol=1.0e-10)


def test_task_ball_and_inversion():
    pytest.importorskip("scipy")
    from scipy.spatial.transform import Rotation

    from tare.goal import TIP, margin, tilt_bound

    b = np.array([0.12, 0.63, -0.81])
    u = np.array([-0.15, 0.22, 0.13])
    H = 0.031
    tol = 0.001
    delta = H * b + [0.0002, 0.0001, 0.0]
    r = 0.014
    center = H * delta / (H**2 - tol**2)
    turn = Rotation.from_rotvec([0.0, -0.04, 0.08])
    limit = tilt_bound(turn.as_matrix(), b, r, u)
    for rho in [r, 0.080]:
        far = b + rho * (b - center) / np.linalg.norm(b - center)
        assert (np.linalg.norm(delta - H * far) <= tol * np.linalg.norm(far)) == (
            margin(delta, b, rho, H) >= 0
        )
    rng = np.random.default_rng(22)
    rays = rng.normal(size=(700, 3))
    candidates = b + r * rays / np.linalg.norm(rays, axis=1)[:, None]
    goals = Rotation.from_rotvec(
        TIP * np.cross(candidates, u) / np.sum(candidates**2, axis=1)[:, None]
    )
    assert max((turn * goals.inv()).magnitude()) <= limit + 1.0e-12


def test_isolated_sensor_jump():
    pytest.importorskip("scipy")
    from tare.sense import Watch

    w = Watch.__new__(Watch)
    w.coeff = np.zeros((1 + 3 * 3 + 9 + 6, 3))
    w.eps = 0.02
    data = np.zeros((88, 3, 3))
    data[23:, 2] = 100.0
    assert w.detect(data)[0] is None
    data[40::2, 2] += 0.5
    assert w.detect(data)[0] == 40


def test_table():
    rows = json.loads((ROOT / "scores.json").read_text())
    assert len(rows) == 100 and {r["seed"] for r in rows} == set(range(327400, 327500))
    assert report(rows) == json.loads((ROOT / "report.json").read_text())
    for r in rows:
        assert r["pair_pass"] == (r["delivered"] and not r["pull"]["commit"])
        if r["final"]:
            assert r["final"]["ok"] == (
                r["final"]["mm"] <= 1 and r["final"]["deg"] <= 0.5
            )
        if r["load"]["commit"] and not r.get("premature"):
            assert r["delivered"] == r["final"]["ok"]
        if "v" in r:
            np.testing.assert_allclose(
                r["motion_mm"],
                85 * np.array(r["v"]) + [0, 0, r["height"] * 1000],
                atol=1.0e-9,
            )
            assert (
                abs(r["tilt_deg"] - np.rad2deg(0.65 * np.linalg.norm(r["v"][:2])))
                < 1.0e-9
            )


def test_reciprocal_gain_ratios():
    pytest.importorskip("scipy")
    from tare.proprio import gains

    rng = np.random.default_rng(88)
    k = np.exp(rng.normal(size=9))
    X = rng.normal(size=(9, 9))
    A = (X.T @ X) / k[:, None] + np.diag(rng.random(9))
    estimated = gains(A)
    np.testing.assert_allclose(estimated / estimated[0], k / k[0], atol=1.0e-10)


def test_common_scale_is_invisible():
    mj = pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from tare.blind import HiddenServo

    a, b = [HiddenServo(231, 8, "load") for _ in range(2)]
    a.time = b.time = 114
    r = b.r
    for m in (r.full, r.empty):
        m.body_mass[:] *= 2
        m.body_inertia[:] *= 2
        mj.mj_setConst(m, mj.MjData(m))
    r.mass *= 2
    r.armature *= 2
    r.viscous *= 2
    b.kp *= 2
    b.kd *= 2
    refs = np.random.default_rng(31).normal(size=(301, r.n)) * 0.004
    np.testing.assert_allclose(a.read(refs), b.read(refs), rtol=0, atol=1.0e-9)
    assert b.r.mass == 2 * a.r.mass


def test_encoder_table():
    from tare.two_report import summarize

    rows = json.loads((ROOT / "blind.json").read_text())
    assert len(rows) == 60 and {r["seed"] for r in rows} == set(range(348200, 348260))
    assert summarize(rows) == json.loads((ROOT / "two_report.json").read_text())
    for r in rows:
        if "identified" in r:
            g = r["identified"]
            assert np.isclose(
                g["mass_per_anchor"] / g["true_mass_per_anchor"],
                g["geometry"]["mass"] / r["mass"],
            )
        if r["final"]:
            assert r["final"]["ok"] == (
                r["final"]["mm"] <= 1 and r["final"]["deg"] <= 0.5
            )
        assert r["pair_pass"] == (r["delivered"] and not r["pull"]["commit"])
