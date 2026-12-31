"""Independent moment identities, exact-support extremizers and recorded decisions."""

import json

import numpy as np

from transport.bounds import Family, audit, pack, symmetric
from transport.extremes import atoms
from transport.report import DATA, compare, recover


def moment(mass, r):
    M = r.T @ (mass[:, None] * r)
    return np.r_[mass.sum(), mass @ r, pack(np.trace(M) * np.eye(3) - M)]


def test_extreme_distributions_are_physical_and_preserve_measurements():
    rng = np.random.default_rng(402)
    for _ in range(5):
        m = rng.uniform(0.03, 0.31, 10)
        v = moment(m, rng.uniform(-0.21, 0.21, (10, 3)))
        a = rng.normal(size=3)
        a /= np.linalg.norm(a)
        f = Family(v, a)
        rows = rng.normal(size=(7, 10))
        lo, hi = f.intervals(rows)
        assert lo.max() <= 1e-10 and hi.min() >= -1e-10
        for sign, values in [(1, hi), (-1, lo)]:
            for row, expected in zip(rows, values, strict=True):
                _, w = f.maximize(sign * f.coefficients(row), True)
                masses, x = atoms(w)
                assert len(masses) <= 4 and masses.min() > 0
                assert np.max(np.linalg.norm(x, axis=1)) <= 0.5200000001
                np.testing.assert_allclose(moment(masses, x), w, atol=1e-9)
                np.testing.assert_allclose(w[:4], v[:4], atol=1e-12)
                np.testing.assert_allclose(symmetric(w[4:] - v[4:]) @ a, 0, atol=1e-12)
                np.testing.assert_allclose((w - v) @ row, expected, atol=2e-10)


def test_limiting_axis_aligned_case():
    f = Family(np.r_[1.0, np.zeros(3), pack(np.diag([0.02, 0.02, 0.04]))], np.eye(3)[2])
    for C in [np.diag([0.0, 0.0, -1.0]), -np.eye(3), np.zeros((3, 3))]:
        v, w = f.maximize(C, True)
        assert np.isfinite(v) and np.isfinite(w).all()
        mass, x = atoms(w)
        np.testing.assert_allclose(moment(mass, x), w, atol=1e-12)


def test_worst_row_replayed_from_observations_only():
    with np.load(DATA / "packets/103017.npz", allow_pickle=False) as packet:
        assert not any(
            k in packet for k in ("mass", "axis", "offset", "inertia", "model")
        )
        solver, free = recover(packet)
        assert solver.rank == 7 and solver.basis.shape == (10, 3)
        interval = []
        for k in ("endpoint", "project"):
            path, u, _ = solver.make(packet["destination"], free, k)
            witness, mid = audit(solver, path, u)
            assert mid.shape == (1900, 6)
            assert witness["unseen"] < 1e-10
            interval.append(witness["radius"])
    assert interval[0] > 0.08 and interval[1] < 0.0003


def test_all_pair_records_and_two_counterexamples():
    def read(name):
        return [
            json.loads(line)
            for line in (DATA / (name + ".jsonl")).read_text().splitlines()
        ]

    rows = read("results")
    assert [r["seed"] for r in rows] == [
        103000 + 4 * i + j for i in (0, 1, 2, 3, 4, 6, 7) for j in range(4)
    ]
    assert compare(rows, read("bounds")) == json.loads(
        (DATA / "summary.json").read_text()
    )
    for r in rows:
        assert r["twin_hold_gap"] < 1e-9 and r["twin_acc_gap"] < 1e-7
        assert r["project"]["allow"] and r["project"]["both"]
    pairs = read("extremes")
    assert [r["seed"] for r in pairs] == [103010, 103017]
    for r in pairs:
        v = [r[s] for s in ("lower", "upper")]
        assert all(z["project"]["passed"] for z in v)
        assert max(z["endpoint"]["maximum"] for z in v) > 0.11
        assert all(z["endpoint"]["hold"] < 0.002 for z in v)
