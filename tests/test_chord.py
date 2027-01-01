"""Algebra and engine tests. The exact parameters below are evaluator-only fixtures."""

import json
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

from chord.audit import reference
from chord.metric import inertia
from chord.outage import tape
from chord.plant import Machine
from chord.world import build, predict
from weave.identify import skew


def exact(r):
    """Move all scalar mass to root in an independent physical parameter set."""
    m, d = r.modes[0]
    mj.mj_forward(m, d)
    n = r.n
    ids = [m.body(f"part{i}").id for i in range(n)] + [m.body("root").id]
    c = d.subtree_com[ids[-1]].copy()
    w = r.axes
    P = r.parent
    o = np.array([d.joint(f"p{i}").xanchor for i in range(n)])
    o += np.sum((d.subtree_com[ids[:-1]] - o) * w, 1)[:, None] * w
    M = m.body_mass.sum()
    f = m.body_mass[ids] / M
    F = m.body_subtreemass[ids[:-1]] / M
    h = F[:, None] * np.cross(w, d.subtree_com[ids[:-1]] - o)
    B = d.ximat[ids].reshape(-1, 3, 3)
    A = skew(d.xipos[ids])
    J = (B * (m.body_inertia[ids] / M)[:, None, :]) @ B.transpose(0, 2, 1) - f[
        :, None, None
    ] * (A @ A)
    shift = -F[:, None, None] * (skew(o) @ skew(o))
    J[:-1] -= shift
    np.add.at(J, P, shift)
    packed = J[:, np.triu_indices(3)[0], np.triu_indices(3)[1]]
    packed[:, [1, 2, 4]] *= 2
    z = np.r_[packed.ravel(), o.ravel(), 1.0, np.zeros(9)]
    return (P, c, h, w), z


@pytest.mark.parametrize("serial", [True, False])
def test_exact_reduction_matches_physical_composite_inertia(serial):
    r = Machine(778, serial=serial)
    model, z = exact(r)
    q = np.random.default_rng(555).uniform(-1.4, 1.4, (11, r.n))
    real = reference(r, q)
    virtual = inertia(model, z, q)
    np.testing.assert_allclose(virtual, real, atol=2.0e-13, rtol=1.0e-12)
    assert np.linalg.eigvalsh(virtual).min() > 0


def test_virtual_motion_with_initial_rates_and_no_drive_torque():
    r = Machine(701, serial=False)
    model, z = exact(r)
    r.dead = np.arange(r.n)
    r.cut()
    rng = np.random.default_rng(404)
    q0 = rng.normal(0, 0.27, r.n)
    v = rng.normal(0, 0.6, r.n)
    omega = np.array([0.27, -0.14, 0.42])
    m = r.modes[0][0]
    r.state[1 + r.idx] = q0
    r.state[1 + m.nq + 3 : 1 + m.nq + 6] = omega
    for i in range(r.n):
        r.state[1 + m.nq + m.joint(f"p{i}").dofadr[0]] = v[i]
    drive = r.drives.copy()
    drive[:, :2] = 0
    drive[:, 2] /= m.body_mass.sum()
    u = np.zeros((100, r.n))
    expected, base, _ = r.execute(u)
    actual, R, _ = predict(build(model, z, drive), u, q0=q0, omega=omega, velocity=v)
    np.testing.assert_allclose(expected, actual, atol=2.0e-8)
    np.testing.assert_allclose(base, R, atol=2.0e-7)


def test_tape_zeros_and_budget():
    u = tape(np.linspace(-0.8, 0.8, 15), np.array([1, 2, 3, 4, 5]), 6)
    assert u.shape == (600, 6)
    assert not np.any(u[:, 0])
    assert np.max(abs(u)) <= 0.8
    assert np.all(u[360:] == u[-1])


def test_archived_denominators():
    here = Path(__file__).resolve().parents[1] / "chord"
    a = json.loads((here / "scores.json").read_text())
    b = json.loads((here / "delivery.json").read_text())
    assert len({r["seed"] for r in a + b}) == 320
    assert (
        sum(
            r.get("full", {}).get("success", False) for r in a if r["group"] != "double"
        )
        == 126
    )
    assert sum(r["world"]["success"] for r in b) == 109
