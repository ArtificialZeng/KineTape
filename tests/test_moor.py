import mujoco as mj
import numpy as np
import pytest

from catfall.motion import sweep
from moor.infer import estimate
from moor.plan import anchor, circle, curve, lift, xy
from moor.rig import Drifter


def reduced(body, loaded, x):
    m, d = body.devices[loaded]
    d.qpos[:] = body.drive @ x[1:]
    d.qpos[2] = x[0]
    mj.mj_forward(m, d)
    mat = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, mat)
    r = np.column_stack((np.eye(m.nv)[:, 2], body.drive))
    return r.T @ (mat - mat[:, :2] @ np.linalg.solve(mat[:2, :2], mat[:2])) @ r


def test_matched_reduced_metric_and_impact():
    a, b = Drifter(8, "light"), Drifter(8, "heavy")
    assert abs(a.theta - b.theta) > 0.30
    assert not np.allclose(a.mass, b.mass)
    assert not np.allclose(abs(a.v), abs(b.v))
    np.testing.assert_allclose(a.b, b.b, atol=1.0e-12)
    rng = np.random.default_rng(40)
    for loaded in [False, True]:
        for _ in range(5):
            x = rng.uniform(-0.8, 0.8, a.n + 1)
            np.testing.assert_allclose(
                reduced(a, loaded, x), reduced(b, loaded, x), rtol=1.0e-11, atol=1.0e-12
            )


@pytest.mark.parametrize("kind", ["light", "heavy", "tree"])
def test_capture_and_world_measurement(kind):
    m = Drifter(7, kind)
    p = sweep(m.n)
    m.move(p[: m.at])
    m.latch()
    a, d = m.devices[1]
    mass = np.empty((a.nv, a.nv))
    mj.mj_fullM(a, d, mass)
    assert max(abs((mass @ d.qvel)[:3])) < 1.0e-5
    m.at = -1
    m.move(p[2400:2700])
    _, _, x, world = m.record[-1]
    yaw = x[-1, 0]
    mj.mj_forward(a, d)
    np.testing.assert_allclose(xy(world[-1]), d.body("load").xpos[:2], atol=1.0e-12)
    rel = (world[-1] - complex(*d.subtree_com[0, :2])) * np.exp(-1j * yaw)
    np.testing.assert_allclose(
        rel, (1 - m.theta) * m.p * (1 + m.b @ x[-1, 1:]), atol=1.0e-10
    )


def test_indistinguishable_under_adaptive_commands():
    a, b = Drifter(16, "light"), Drifter(16, "heavy")
    a.at = b.at = 215
    rng = np.random.default_rng(258)
    u = rng.uniform(-0.28, 0.28, (600, a.n))
    for t in range(0, 600, 12):
        # Generate each side's next move solely from its own measurements.
        for robot in (a, b):
            y = robot.record[-1][1][-1, 1:] if t else np.zeros(a.n)
            robot.move(u[t : t + 12] + 0.15 * np.sin(y))
        np.testing.assert_allclose(
            a.record[-1][1], b.record[-1][1], atol=1.0e-10, rtol=0.0
        )
    np.testing.assert_allclose(
        abs(a.start - a.origin) / abs(b.start - b.origin), 0.86 / 0.55, atol=1.0e-9
    )
    assert max(abs(a.record[-1][-1] - b.record[-1][-1])) > 0.0001


def test_lifted_loop_preserves_world_target():
    m = Drifter(9, "light")
    obs = m.move(sweep(m.n)[:4000])
    e = estimate(obs, m.at - 1, sweep(m.n)[:4000])
    w = (1 + e.cargo @ obs[m.at - 1, 1:]) * (1 + m.goal)
    v, peak = anchor(e.cargo, w, m.turn)
    a, b, power = curve(e, v @ xy(w - 1), 0.975 - peak, v, w)
    ring = circle(a, b) * 0.05
    angle = lift(e, ring, v, w)
    assert np.isclose(angle[-1], np.pi * 0.05**2 * power, rtol=0.02)
    q = ring + xy(w * np.exp(-1j * angle) - 1) @ v.T
    np.testing.assert_allclose(np.exp(1j * angle) * (1 + q @ e.cargo), w, atol=1.0e-10)


def test_metric_obstruction_and_one_chord():
    # Both runs see the same survey. Only this evaluator sees cargo coordinates.
    bodies = [Drifter(44, kind, steps=8) for kind in ["light", "heavy"]]
    radii, normalized = [], []
    for m in bodies:
        m.move(sweep(m.n)[:4000])
        _, _, x, world = m.record[0]
        q = x[m.at - 1 :, 1:]
        yaw = x[m.at - 1 :, 0]
        z = np.exp(1j * (yaw - yaw[0])) * (1 + q @ m.b) / (1 + q[0] @ m.b) - 1
        radii.append(abs(m.start - m.origin))
        normalized.append(z)
        j = np.argmax(abs(z))
        chord = abs(world[m.at - 1 + j] - world[m.at - 1])
        assert chord / abs(z[j]) == pytest.approx(radii[-1], abs=2.0e-8)
    np.testing.assert_allclose(*normalized, atol=1.0e-10)
    r = np.array(radii)
    d = 0.020
    lower = d * 0.31 / 1.41
    np.testing.assert_allclose(abs(r * (2 * d / r.sum()) - d), lower)
    assert min(abs(normalized[0][:, None] * r - d).max(axis=1)) >= lower - 1.0e-10


def test_draws_and_failure_accounting():
    from moor.report import report

    groups = list(report().values())
    assert sum(t["bodies"] for t in groups) == 240
    assert sum(t["draws"] for t in groups) == 160
    assert [t["lift"]["complete"] for t in groups] == [47, 43, 23, 4]
    assert [t["blend"]["terminal"] for t in groups] == [48, 43, 24, 4]
    for t in groups:
        assert sum(t["decisions"].values()) == t["draws"]
        assert t["placed"] == t["exact_event_on_go"] == t["decisions"]["go"]
        for gap in t.get("pair_gap", {}).values():
            assert gap["unequal"] == 0 and gap["below"] == t["draws"]
