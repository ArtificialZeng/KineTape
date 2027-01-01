"""Mathematics, physical-coordinate reduction, endpoint argument and cohort accounting."""

import json

import numpy as np
import pytest

from odometer.report import HERE, report
from odometer.stop import HIGH, LOW, RATE, envelope, minimax


@pytest.mark.parametrize("d", [0.5, 0.84, 1.0, 1.39, 1.5])
def test_reachable_scalar_extremes(d):
    distance, error = minimax(d, 0.117, 0.003)
    x = np.linspace(0, distance, 20001)
    lower = np.maximum(LOW, d - 0.003 - RATE * x)
    upper = np.minimum(HIGH, d + 0.003 + RATE * x)
    areas = envelope(d, distance, 0.003)
    for y, z in zip((lower, upper), areas, strict=True):
        integral = (y[:-1] + y[1:]).mean() * distance / 2
        assert integral == pytest.approx(z, abs=1e-9)
    assert sum(areas) == pytest.approx(2 * 0.117, abs=2e-11)
    for step in (-1e-5, 1e-5):
        a, b = envelope(d, distance + step, 0.003)
        assert max(0.117 - a, b - 0.117) > error


def test_prefix_equivalence_and_nonlinear_dynamics():
    pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from odometer.rig import experiment, fork
    from tare.blind import HiddenServo

    sim = HiddenServo(33090, 6, "load")
    sim.drive.couple()
    sim.clock = sim.time + 1
    rng = np.random.default_rng(331)
    approach = rng.normal(0, 0.01, (3, sim.r.n))
    gears, *_ = experiment(sim.r, approach, 33090)
    motion = rng.normal(0, 0.003, (50, sim.r.n))
    a, b = [fork(sim, g) for g in gears]
    y = a.read(motion)
    assert np.max(abs(y[:, 0])) < 0.045
    np.testing.assert_array_equal(y, b.read(motion))
    np.testing.assert_allclose(sim.read(motion), y, atol=1e-12)


def test_virtual_work_bias_against_finite_differences():
    mj = pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from odometer.rig import experiment, fork
    from tare.blind import HiddenServo

    sim = HiddenServo(33090, 6, "load")
    sim.drive.couple()
    rng = np.random.default_rng(780)
    n, r = sim.r.n, sim.r
    g = experiment(r, rng.normal(0, 0.01, (3, n)), 33090)[0][0]
    s = fork(sim, g)
    q = rng.uniform(0.078, 0.102, n)
    v = rng.uniform(-0.48, 0.48, n)
    m = s.drive.m

    def energy(x):
        # Calculate the pullback using independently differenced positions.
        h = np.eye(n) * 1e-6
        J = r.map @ ((g.image(x + h) - g.image(x - h)) / (2e-6)).T
        d = mj.MjData(m)
        d.qpos[:] = r.map @ g.image(x)
        mj.mj_forward(m, d)
        M = np.empty((m.nv, m.nv))
        mj.mj_fullM(m, d, M)
        potential = -float(m.body_mass @ d.xipos @ m.opt.gravity)
        return J.T @ M @ J + np.diag(r.armature), potential

    h = 1e-5
    dM, dU = zip(
        *[
            ((a - c) / (2 * h), (b - d) / (2 * h))
            for e in np.eye(n) * h
            for (a, b), (c, d) in [(energy(q + e), energy(q - e))]
        ],
        strict=True,
    )
    M = energy(q)[0]
    b = (
        np.einsum("kij,j,k->i", dM, v, v)
        - 0.5 * np.einsum("ijk,j,k->i", dM, v, v)
        + dU
        + r.viscous * v
    )
    s.drive.q = q.copy()
    s.drive.v = v.copy()
    ref = q + 0.0005
    s.step(ref)
    implied = s.kp * (ref - s.drive.q) - s.kd * s.drive.v - M @ (s.drive.v - v) * 1000.0
    np.testing.assert_allclose(implied, b, atol=1e-5)


def test_proximal_movement_leaves_suffix_cross_terms_invariant():
    mj = pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from odometer.rig import experiment
    from plumb.rig import Machine

    rng = np.random.default_rng(771)
    r = Machine(33090, 6)
    g = experiment(r, rng.normal(0, 0.01, (3, r.n)), 33090)[0][1]

    def inertia(q):
        d = mj.MjData(r.full)
        d.qpos[:] = r.map @ g.image(q)
        mj.mj_forward(r.full, d)
        M = np.empty((r.full.nv, r.full.nv))
        mj.mj_fullM(r.full, d, M)
        J = r.map.copy()
        J[:, g.ports] *= g.at(q[g.ports])[1]
        return J.T @ M @ J + np.diag(r.armature)

    x = np.zeros(r.n)
    base = inertia(x)
    for k, i in enumerate(r.path[:-1]):
        x[i] = rng.uniform(0.12, 0.29)
        ratio = g.at(x[g.ports])[1][k]
        rest = r.path[k + 1 :]
        np.testing.assert_allclose(
            inertia(x)[i, rest], ratio * base[i, rest], atol=1e-12
        )


def test_orientation_lower_bound_for_unrelated_outer_angles():
    pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from scipy.spatial.transform import Rotation

    from odometer.rig import bound, experiment, spins
    from plumb.rig import Machine

    rng = np.random.default_rng(226)
    r = Machine(33098, 6)
    gears, goal, *_ = experiment(r, rng.normal(0, 0.01, (3, r.n)), 33098)
    lower = bound(r, goal, gears)
    assert lower > 0.5
    u, j, w = spins(r)
    a = r.W[u] / np.linalg.norm(r.W[u])
    b = r.W[w] / np.linalg.norm(r.W[w])
    R = r.pose(goal)[1]
    for x in np.linspace(-0.5, 0.5, 75):
        error = []
        for g in gears:
            q = rng.uniform(-0.5, 0.5, r.n)
            q[j] = x
            S = r.pose(g.image(q))[1]
            polar = abs(np.arccos(a @ S @ b) - np.arccos(a @ R @ b))
            assert polar <= Rotation.from_matrix(S @ R.T).magnitude() + 1e-11
            error.append(np.rad2deg(polar))
        assert max(error) >= lower


def test_outcomes():
    rows = json.loads((HERE / "scores.json").read_text())
    totals = json.loads((HERE / "report.json").read_text())
    assert report(rows) == totals
    for r in rows:
        assert r["prefix_max"] < 0.045
        for key in ("slow", "fast"):
            a = r[key]["active"]
            assert a["pass"] == (a["sent"] and a["physical"] and r["pull"] is None)
            assert a["ok"] == (a["mm"] <= 1 and a["deg"] <= 0.5)
            assert all(x["tail"] <= 0.15 for x in r[key]["axes"].values())
    assert totals["three"]["certificate"] == 48
    assert totals["varied"]["pairs"] == 24
