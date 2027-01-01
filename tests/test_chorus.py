"""Structural identities and numerical checks independent of the solver's decisions."""

import json
from itertools import combinations
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from chorus.certify import verify
from chorus.plan import Problem, prepare
from chorus.report import summary
from chorus.robust import generate, residual
from chorus.rotors import apply, mechanism, torque
from chorus.words import AXES, compile_table, evaluate, gate, subsets
from drift.plant import Flight
from drift.survey import survey

HERE = Path(__file__).parents[1] / "chorus"


def test_nested_gate_is_identity_until_inputs_present():
    target = Rotation.from_rotvec([0.8, -0.49, -0.13]).as_matrix()
    word = np.array(gate((1, 2, 4, 5), target))
    for L in range(7):
        for S in combinations(range(6), L):
            y = evaluate(word, np.isin(np.arange(6), S))
            np.testing.assert_allclose(
                y, target if {1, 2, 4, 5}.issubset(S) else np.eye(3), atol=2.0e-13
            )
    np.testing.assert_allclose(
        np.bincount(word[:, 0].astype(int), weights=word[:, 1]), 0.0, atol=2.0e-13
    )


def test_arbitrary_table_with_closed_ports():
    t = dict(
        zip(subsets(4), Rotation.random(11, random_state=418).as_matrix(), strict=True)
    )
    word = compile_table(t)
    for s, y in t.items():
        np.testing.assert_allclose(
            evaluate(word, np.isin(np.arange(6), s)), y, atol=1.0e-12
        )
    with pytest.raises(ValueError):
        compile_table({(5,): np.eye(3)})


def test_each_torque_doublet_moves_the_expected_axis():
    import mujoco as mj

    np.testing.assert_allclose(AXES.T @ AXES, 2 * np.eye(3), atol=1.0e-14)
    m = mechanism(19)
    d = mj.MjData(m)
    # Different integration grid from the archived run.
    for j in range(6):
        word = np.array([[j, -1.35]])
        x = apply(m, d, torque(word), np.ones(6), 19)
        np.testing.assert_allclose(
            Rotation.from_quat(x[-1, 4:8], scalar_first=True).as_rotvec(),
            -1.35 * AXES[j],
            atol=3.0e-13,
        )
        G = np.eye(6) - AXES @ AXES.T / 8
        np.testing.assert_allclose(
            G @ x[-1, 8:14], np.eye(6)[j] * 6 * 1.35, atol=2.0e-12
        )
        np.testing.assert_allclose(x[-1, 14:], 0.0, atol=3.0e-13)


def test_certificate_coverage_and_failure_on_broken_tape():
    pulses = json.loads((HERE / "pulses.json").read_text())
    cert = json.loads((HERE / "certificate.json").read_text())
    for key, n, p in [("7", 5, 2), ("57", 2, 1)]:
        check = verify(pulses[key], n, p)
        assert check == cert[key] and len(check["cases"]) == int(key)
        assert check["worst_nanodegrees"] <= 250_000_000
    # Even a balanced but ineffective pair must be rejected.
    with pytest.raises(ArithmeticError):
        verify([[0, 1], [0, -1]], 5, 2)


def test_gain_differential_against_perturbation():
    data = generate(7, 8, 102, 0.31)
    x = data[-1]
    r, J = residual(data, x)
    dx = data[-2](np.random.default_rng(102).normal(size=len(x)))
    dy = (
        residual(data, x + 1.0e-6 * dx, False) - residual(data, x - 1.0e-6 * dx, False)
    ) / 2.0e-6
    # The first block uses a left rotation increment, not log-coordinate rates.
    np.testing.assert_allclose((J @ dx)[21:], dy[21:], rtol=1.0e-6, atol=2.0e-8)
    assert np.linalg.norm(r) > 0


def test_port_masking_and_sampled_tangent():
    r = Flight(118, True, "normal")
    raw, u = survey(6, r.sites, r.play)
    w = np.tile(u[-1], (220, 1))
    prefix = {
        "survey": np.column_stack((u, *raw)),
        "approach": np.column_stack((w, *r.play(w))),
    }
    start, _ = prepare(prefix, r.goal)
    p = Problem(start, knots=5, period=48, rise=16, indices=(400, 500))
    rng = np.random.default_rng(52)
    x = rng.uniform(-0.4, 0.4, 30)
    dx = rng.normal(size=30)
    dx[-6:] = 0
    _, q = p.evaluate(x)
    J = p.derivative(x, q)
    _, perturbed = p.evaluate(x + 1.0e-6 * dx)
    fd = (
        np.concatenate(
            [
                Rotation.from_matrix(
                    b[1][p.indices] @ a[1][p.indices].transpose(0, 2, 1)
                )
                .as_rotvec()
                .ravel()
                for a, b in zip(q, perturbed, strict=True)
            ]
        )
        / 1.0e-6
    )
    assert np.linalg.norm(fd - J @ dx) < 0.05 * np.linalg.norm(fd)
    for j in range(6):
        assert not np.any(J[6 * (j + 1) : 6 * (j + 2), j::6])


def test_frozen_denominators_and_controls():
    report = summary()
    assert report == json.loads((HERE / "report.json").read_text())
    for n in ("fresh", "matched"):
        rows = json.loads((HERE / (n + ".json")).read_text())
        assert len({r["seed"] for r in rows}) == len(rows) == 96
        for row in rows:
            for arm in ["blind", "reverse", "nominal"] if n == "fresh" else ["blind"]:
                r = row[arm]
                hit = np.array(r["deg"]) <= 0.25
                if n == "fresh":
                    hit &= np.array(r["drift"]) <= 0.001
                assert hit.shape == (7,)
                np.testing.assert_array_equal(hit, r["hits"])
                assert r["success"] == bool(hit.all())
            if n == "fresh":
                assert (
                    abs(row["blind"]["variation"] - row["reverse"]["variation"])
                    < 1.0e-9
                )
    for k in ("turn", "map"):
        assert report["rotors"][k]["cases"] == 57
    assert report["fresh"]["all"]["blind"]["all_routes"] == 76
    assert report["matched"]["all"]["blind"]["all_routes"] == 68
