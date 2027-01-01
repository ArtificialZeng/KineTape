import json
from pathlib import Path

import numpy as np
import pytest

from catfall.afloat import recover


def law(theta):
    """Two slides, three positive link masses and a stationary payload at radius one."""
    k = 0.25
    M = k / theta
    cargo_mass = k / (1 - theta)
    score = np.array([0.5, 1.0 / 6])
    f = score / (theta + score)
    b = np.array([-0.25, -0.125j])
    v = -b / f
    mass = M * np.array([1 - f[0], f[0] - f[1], f[1]])
    assert np.all(mass > 0)
    # All free home COMs are at zero. Total free central moment is one.
    forms = []
    for loaded in [False, True]:
        weights = np.r_[mass, cargo_mass * loaded]
        home = np.array([0.0, 0.0, 0.0, 1.0])
        jac = np.array([[0, 0], [1, 0], [1, 1], [0, 0]]) * v
        home -= np.average(home, weights=weights)
        jac -= np.average(jac, axis=0, weights=weights)
        C = 1 + 0.05 * loaded + (weights * home) @ home
        forms.append(((weights * home) @ jac / C, (jac.conj().T * weights) @ jac / C))
    return forms, v, mass / cargo_mass, b


def test_two_distinct_load_ratios_same_yaw_law():
    a = law(1 / 3)
    b = law(0.5)
    assert not np.allclose(a[1], b[1])
    assert not np.allclose(a[2], b[2])
    for p, q in zip(a[0], b[0], strict=True):
        for x, y in zip(p, q, strict=True):
            np.testing.assert_allclose(x, y, atol=1e-14)
    e = recover(*a[0])
    np.testing.assert_allclose(e.cargo, a[3])
    assert e.theta is None and e.parent.tolist() == [-1, 0]
    with pytest.raises(ValueError):
        e.member()
    capture = np.array([0.12, -0.21])
    goal = 0.05 + 0.065j
    command = e.target(capture, goal)
    assert max(abs(command)) < 1.0
    for theta, body in [(1 / 3, a), (0.5, b)]:
        axes, mass = e.member(theta)

        # Compute the actual translating COM in each physical world, using
        # hidden masses and vectors rather than the estimated cargo map.
        def relative(q, model=body):
            positions = np.r_[0.0, np.cumsum(model[1] * q), 1.0]
            com = np.average(positions, weights=np.r_[model[2], 1.0])
            return 1 - com

        assert abs(relative(command) / relative(capture) - 1 - goal) < 1.0e-12
        np.testing.assert_allclose(axes, body[1])
        np.testing.assert_allclose(mass, body[2][[1, 2, 0]])


def test_jets_cover_both_cases():
    rows = json.loads(
        (Path(__file__).resolve().parents[1] / "catfall" / "jets.json").read_text()
    )
    assert len({r["seed"] for r in rows}) == 32
    for r in rows:
        assert r["tree"] and r["cargo_error"] < 1.0e-8
        if r["kind"] == "chain":
            assert r["fraction"] is None
        else:
            assert r["mass_error"] < 1.0e-7
            assert r["axis_error"] < 1.0e-7
