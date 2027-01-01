"""Graph ambiguity, path recovery, kinematic bound and published accounting."""

import json

import numpy as np
import pytest

from crossdrive.report import HERE, TWINS, report


def products(n, edges, d):
    M = np.eye(n) * 3.1
    for i, j in edges:
        M[i, j] = M[j, i] = 0.26 * (-1) ** (i + j)
    H = M * d[None, :] * d[:, None] + np.diag(np.arange(n) + 0.75)
    return M, H


def test_unanchored_tree_null_direction_and_two_repairs():
    pytest.importorskip("scipy")
    from crossdrive.graph import scale

    d = np.array([1.0, 1.08, 0.83, 1.25, 0.94])
    x = np.full(5, 0.12)
    tree = [(j, j + 1) for j in range(4)]
    M, H = products(5, tree, d)
    alt = d * 1.1 ** np.array([1, -1, 1, -1, 1])
    np.testing.assert_allclose(np.triu(H, 1), np.triu(products(5, tree, alt)[1], 1))
    assert scale(M, H, x)[1] == 0
    for edges, pose in ((tree, np.r_[0.03, x[1:]]), (tree + [(2, 4)], x)):
        estimate, sv, error = scale(*products(5, edges, d), pose)
        assert sv > 0 and error < 1e-12
        np.testing.assert_allclose(estimate, d, atol=1e-12)


def test_components_must_be_checked_separately():
    pytest.importorskip("scipy")
    from crossdrive.graph import scale

    edges = [(0, 1), (1, 2), (2, 0), (3, 4)]
    x = np.full(5, 0.12)
    M, H = products(5, edges, np.ones(5))
    assert scale(M, H, x)[1] == 0
    x[3] = 0.0
    assert scale(M, H, x)[1] > 0


def test_feedback_recovers_missing_configuration_from_moving_products():
    pytest.importorskip("scipy")
    from scipy.integrate import solve_ivp

    from crossdrive.graph import scale

    # Pose-dependent rigid coupling with all three drives moving.
    def model(s):
        a, b, c = 0.35 + 0.42 * s[1], -0.31 + 0.25 * s[0], 0.22 + 0.36 * s[2]
        return np.array([[2.0, a, b], [a, 2.0, c], [b, c, 2.0]])

    start = np.array([0.05, 0.05, 0.05])
    v = np.array([0.21, 0.18, 0.16])
    amp = np.array([0.25, -0.16, 0.33])

    def rhs(t, z):
        d = 1 + amp * t * t
        s = start + v * (t + amp * t**3 / 3)
        H = d[:, None] * model(s) * d + np.diag([0.31, 1.6, 0.72])
        return v * scale(model(z), H, start + v * t)[0]

    recovered = solve_ivp(rhs, (0, 1), start, rtol=1e-10, atol=1e-12)
    expected = start + v * (1 + amp / 3)
    np.testing.assert_allclose(recovered.y[:, -1], expected, atol=1e-9, rtol=0)


def test_full_mujoco_inertia_in_motor_coordinates():
    mj = pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from crossdrive.graph import scale
    from crossdrive.rig import draw
    from plumb.rig import Machine

    r = Machine(1570839, 6)
    rng = np.random.default_rng(22)
    gs, *_ = draw(r, rng.normal(0, 0.01, (3, r.n)), 1570839)
    o = r.path
    x = rng.uniform(0.08, 0.19, r.n)
    for g in gs:
        d = mj.MjData(r.full)
        d.qpos[:] = r.map @ g.image(x)
        mj.mj_forward(r.full, d)
        metric = np.empty((r.full.nv, r.full.nv))
        mj.mj_fullM(r.full, d, metric)
        B = r.map[:, o]
        step = np.eye(r.n)[o] * 1e-6
        J = r.map @ ((g.image(x + step) - g.image(x - step)) / (2e-6)).T
        H = J.T @ metric @ J + np.diag(r.armature[o])
        y, sv, _ = scale(B.T @ metric @ B, H, x[o])
        assert sv > 0
        np.testing.assert_allclose(y, g.at(x[o])[1], atol=1e-9, rtol=0)


def test_tip_lower_bound_allows_different_earlier_axes():
    pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from scipy.spatial.transform import Rotation

    from crossdrive.rig import bound, draw
    from plumb.rig import Machine

    r = Machine(1570839, 6)
    rng = np.random.default_rng(440)
    gs, target, *_ = draw(r, rng.normal(0, 0.01, (3, r.n)), 1570839)
    R = r.pose(target)[1]
    lower = bound(r, target, gs, 0.0004)
    assert lower > 0.5
    for tip in np.linspace(-0.5, 0.5, 31):
        worst = 0.0
        for g in gs:
            x = rng.uniform(-0.5, 0.5, r.n)
            x[r.path[-1]] = tip + rng.uniform(-0.0004, 0.0004)
            Q = r.pose(g.image(x))[1]
            worst = max(worst, np.degrees(Rotation.from_matrix(Q @ R.T).magnitude()))
        assert worst >= lower


def test_full_accounting_and_no_success_on_decline():
    rows = json.loads((HERE / "scores.json").read_text())
    traces = json.loads((HERE / "traces.json").read_text())
    assert len({r["seed"] for r in rows}) == len(rows) == len(traces) == 60
    assert [r["seed"] for r in rows[36:]] == list(range(1590700, 1590724))
    assert report(rows) == json.loads((HERE / "report.json").read_text())
    for r, d in zip(rows, traces, strict=True):
        assert r["prefix_max"] < 0.045
        for key in TWINS:
            w = r[key]
            assert (key in d) == ("knots" in w)
            u = w["active"]
            assert u["pass"] == (u["sent"] and u["physical"] and r["pull"] is None)
            if key in d:
                assert d[key]["ticks"][-1] == w["ticks"]
                assert len(d[key]["d"][-1]) == len(r["order"])
