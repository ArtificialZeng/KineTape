import mujoco as mj
import numpy as np
import pytest

from catfall.connection import decode, features
from catfall.identify import identify, joint, seed
from catfall.motion import HZ, sweep
from catfall.rig import Bearing
from catfall.steer import circle, geometry, plane, predict, terminal
from spindle.policy import ancestry


def synthetic(m, loaded, rng):
    # Independent exact momentum jets. The estimator sees only the projected rows.
    model, d = m.devices[loaded]
    rows = []
    mat = np.empty((model.nv, model.nv))
    for _ in range(360):
        p, v = rng.normal(0, 0.18, (2, m.n + 1))
        d.qpos[:] = m.drive @ p
        mj.mj_forward(model, d)
        mj.mj_fullM(model, d, mat)
        v[0] = 0.0
        v[0] = -(mat[0] @ (m.drive @ v) + m.drag * p[0] / HZ) / mat[0, 0]
        rows.append((p, v))
    return features(*map(np.stack, zip(*rows, strict=True)))


@pytest.mark.parametrize("family", ["grid", "random", "fork"])
def test_exact_passive_momentum(family):
    m = Bearing(1, family, drag=0.003)
    rng = np.random.default_rng(1)
    a, b = [synthetic(m, loaded, rng) for loaded in (False, True)]
    f, g = decode(a, m.n), decode(b, m.n)
    e = joint(a, b, m.n, seed(f, g))
    assert e.tip == m.tip and np.array_equal(e.parent, m.parent)
    np.testing.assert_allclose(e.axes, m.v / m.p, rtol=1.0e-6)
    np.testing.assert_allclose(e.mass, m.mass / m.load, rtol=1.0e-6)
    assert e.decay > 0.0
    # A rank-one payload aligns two independently normalized coefficients.
    delta = e.scale * g[1] - f[1]
    assert np.linalg.eigvalsh(delta)[-1] > 0.0
    assert np.linalg.svd(delta, compute_uv=False)[1] < 1.0e-7


def test_capture_conservation_and_independent_fork():
    m = Bearing(17)
    m.at = 200
    m.move(sweep(m.n)[:200])
    x = m.momentum_residual()
    v = m.devices[0][1].qvel.copy()
    m.latch()
    assert abs(m.momentum_residual() - x) < 1.0e-12
    assert np.linalg.norm(v - m.devices[1][1].qvel) > 0.01
    assert m.devices[1][1].qfrc_applied[0] == 0
    other = m.fork()
    other.at = 0
    other.move(sweep(m.n)[200:240])
    assert other.devices[1][1].qfrc_applied[0] == 0
    np.testing.assert_allclose(m.ground @ m.devices[1][1].qpos, m.dock)
    assert not np.allclose(other.devices[1][1].qpos, m.devices[1][1].qpos)


def test_loaded_geometry():
    m = Bearing(2, "grid")
    obs = m.move(sweep(m.n))
    e = identify(obs, m.at - 1)
    _, q = terminal(e, m.dock[1:], m.goal)
    a, b, power = plane(e, q)
    assert power > 0.0
    assert max(abs(a[e.paths[e.tip]])) == 0.0
    assert max(abs(b[e.paths[e.tip]])) == 0.0
    x, y, _ = plane(e, q, False)
    np.testing.assert_allclose(
        (e.axes * e.paths[e.tip]) @ np.column_stack((x, y)), 0.0, atol=1.0e-10
    )
    _, _, curvature = geometry(e, q)
    path = q + 0.0005 * circle(a, b, np.linspace(0, 2 * np.pi, 1001))
    phase = predict(e, path)
    assert np.isclose(phase / (np.pi * 0.0005**2), a @ curvature @ b, rtol=0.0001)
    assert np.isclose(phase, -predict(e, path[::-1]))
    assert np.isclose(phase, predict(e, np.repeat(path, 2, axis=0)))
    # Compare the scorer's forward kinematics with MuJoCo body origins.
    model, data = m.devices[1]
    pos = m.ground @ data.qpos
    mj.mj_kinematics(model, data)
    for i in m.leaves:
        pt = data.body(f"b{i}").xpos
        expected = (ancestry(m.parent)[i] * m.v) @ pos[1:]
        assert abs(expected - complex(*pt[:2]) * np.exp(-1j * pos[0])) < 1.0e-10


def test_all_published_groups_and_failures():
    from catfall.report import rows, summary
    from catfall.study import cases

    data = rows()
    assert [
        (r["group"], r["seed"], r["family"], r["sigma"], r["drag"]) for r in data
    ] == list(cases())
    assert len({r["seed"] for r in data}) == 248
    s = summary(data)
    assert (s["main"]["idle"]["passes"], s["main"]["null"]["passes"]) == (126, 104)
    assert s["noise"]["decisions"]["drag"] == 2
    assert s["forced_drag"]["would_pass"] == 11
    assert s["forced_drag"]["heading_after_hold"] == 0
    assert s["shock"]["committed"] == 0
