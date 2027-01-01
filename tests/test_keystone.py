from types import SimpleNamespace

import numpy as np
import pytest
from scipy.integrate import quad

from keystone.chord import REST, area, moments, shoot, tail
from keystone.report import MODES, paired, rows, sign


def law():
    rng = np.random.default_rng(283)
    a = rng.normal(size=(7, 5)) + 1j * rng.normal(size=(7, 5))
    z = a.conj().T @ a * 0.004
    return SimpleNamespace(
        cargo=np.array([0.25, 0.20j, 0.03j, -0.08, 0.1 + 0.1j]),
        lin=np.array([0.08j, 0.02, -0.11j, 0.02 + 0.06j, 0.01j]),
        z=z,
        lag=np.full(5, 0.032),
    )


@pytest.mark.parametrize(
    "r,w", [(0, 0), (0.2, 0.04), (0.8, 0.1), (-0.6, 1.2), (-3.0, 9.01)]
)
def test_angular_quadrature(r, w):
    for s in (0.25, 1.0):
        ref = quad(lambda t: 1 / (1 + 2 * r * t + w * t * t), 0, s, epsabs=1e-12)[0]
        assert area(1.0, r, w, s) == pytest.approx(ref, rel=2e-12)


def test_singular_inertia_rejected():
    with pytest.raises(ValueError):
        area(1, -2.0, 1.0)


@pytest.mark.parametrize("psi", [-0.023, 0.0, 0.019])
def test_finite_recoil_from_local_connection(psi):
    e = law()
    q = np.array([0.18, 0.1, 0.01, -0.02, 0.09])
    r = 0.019 - 0.012j
    d = shoot(e, q, r, psi)
    assert d is not None

    def yaw(t):
        i, _, b = moments(e, q + t * d)
        return -(b @ d) / i

    start = 1 + e.cargo @ q
    for s in np.linspace(0, 1, 13):
        phi = quad(yaw, 0, s)[0]
        z = np.exp(1j * phi) * (1 + e.cargo @ (q + s * d))
        if not psi:
            assert abs(phi) < 1e-12 and abs(z - start - s * r) < 1e-12
        if s == 1:
            assert abs(phi - psi) < 1e-10 and abs(z - start - r) < 2e-10


def test_no_redundancy_falls_back_to_hold():
    e = law()
    e.lin[:] = 0
    cmd, kind = tail(e, np.zeros(5), 0.016j, 0.01, "chord")
    assert cmd.shape == (REST, 5) and not cmd.any() and kind == "hold"


def test_twin_denominator_and_exact_sign():
    data = [
        {"seed": 0, "beam": {"success": False}, "chord": {"success": True}},
        {"seed": 0, "beam": {"success": True}, "chord": {"success": False}},
        {"seed": 1, "beam": {"success": False}, "chord": {"success": True}},
    ]
    test = paired(data, "beam")
    assert test["gains"] == 1 and test["losses"] == 0
    assert sign(11, 2) == pytest.approx(184 / 8192)


def test_common_commit_and_time_accounting():
    data = rows()
    assert len({r["seed"] for r in data}) == 156 and len(data) == 208
    for r in data:
        for m in MODES:
            a = r.get(m, {})
            if "final" in a:
                ticks = r["commit"] + 1400 + 2900 * (a["correct"] + a["route"])
                assert ticks == round(a["seconds"] * 400)
                if m != "beam":
                    assert a["shots"][-1]["tick"] + REST == ticks - r["commit"]
            else:
                assert not a.get("success")
