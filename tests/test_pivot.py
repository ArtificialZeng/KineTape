"""Algebra, a physical witness, the public evidence and the policy boundary."""

import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from pivot.geometry import motion
from pivot.report import read, report
from pivot.twins import family, trial
from weave.identify import forward, matvec


def test_gauge_on_random_motion_and_rigid_load():
    rng = np.random.default_rng(5508)
    for n in range(2, 10):
        scale = 1.37
        shared, a, b = family(90 + n, n, scale)
        frac = shared[0]

        # Point coefficients by link, independent of the generator's covariance formula.
        def params(body, n=n, frac=frac):
            M, theta, v, z, E, _ = body
            C = np.zeros((n + 1, n + 1, 3))
            for i in range(n + 1):
                C[i, i] = z[i]
                C[i, :i] = v[:i]
            ell = np.einsum("k,kia->ia", frac, C)
            K = M * np.einsum("k,kia,kjb->iajb", frac, C - ell, C - ell)
            for i in range(n + 1):
                K[i, :, i, :] += E[i]
            assert np.linalg.eigvalsh(E).min() > 0
            return ell, K, v - ell, theta

        ell, K, x, t = params(a)
        e, L, y, u = params(b)
        np.testing.assert_allclose(e, ell, atol=1.0e-14)
        np.testing.assert_allclose(K, L, atol=1.0e-14)
        A = Rotation.random(n + 1, random_state=rng).as_matrix() - np.eye(3)
        dx = matvec(A, x).sum(0)
        dy = matvec(A, y).sum(0)
        np.testing.assert_allclose(t * dx, u * dy, atol=1.0e-14)
        np.testing.assert_allclose((1 - u) * dy, (scale - t) * dx, atol=1.0e-14)


def test_tree_offsets_and_transport_in_arbitrary_frames():
    rng = np.random.default_rng(917)
    P = np.array([4, 5, -1, 4, 2, -1])
    c = rng.normal(size=3)
    w = Rotation.random(6, random_state=rng).apply([0.0, 1.0, 0.0])
    h = np.cross(w, rng.normal(size=w.shape))
    q = rng.normal(size=(43, len(P)))
    R = Rotation.random(len(q), random_state=rng).as_matrix()
    Q, ell, _ = motion((P, c, h, w), q, R)
    np.testing.assert_allclose(
        matvec(Q, ell).sum(1), matvec(R, c + forward(q, P, h, w)), atol=1.0e-13
    )
    offsets = rng.normal(size=w.shape)
    p = rng.normal(size=3)
    b = np.zeros_like(h)
    path = [2, 4, 0]
    b[path] = np.cross(w[path], p - offsets[path])
    base = matvec(R, p + forward(q, P, b, w))
    for shift in [0.0, 5.0]:
        o = offsets + shift * w
        transported = Q[:, 0] @ p + sum((Q[:, P[j]] - Q[:, j]) @ o[j] for j in path)
        np.testing.assert_allclose(base, transported, atol=1.0e-13)


def test_one_independent_dynamics_witness():
    row = trial(911)
    for name in ["empty", "loaded"]:
        assert row[name]["relative_metric"] < 1.0e-12
        assert row[name]["max_pose"] < 1.0e-10
    assert row["pivot"]["relative_metric"] > 1.0e-4
    assert row["pivot"]["max_pose"] > 1.0e-6
    assert row["scale_error"] < 1.0e-7
    assert row["bound_mm"] > 1.0


def test_branch_cross_term_with_free_translation_eliminated():
    import mujoco as mj

    from recoil.plant import Rig

    rig = Rig(723)
    m, d = rig.modes[0]
    A = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, A)
    K = A[3:, 3:] - A[3:, :3] @ np.linalg.solve(A[:3, :3], A[:3, 3:])
    J = np.zeros((3, m.nv))
    mj.mj_jacSubtreeCom(m, d, J, m.body("root").id)

    def path(j):
        p = set()
        while j != -1:
            p.add(j)
            j = rig.parent[j]
        return p

    signals = []
    for i, j in zip(*np.triu_indices(6, 1), strict=True):
        if i in path(j) or j in path(i):
            continue
        a, b = [m.joint(f"p{x}").dofadr[0] for x in (i, j)]
        expected = -m.body_mass.sum() * (J[:, a] @ J[:, b])
        np.testing.assert_allclose(K[a - 3, b - 3], expected, atol=1.0e-14)
        signals.append(abs(expected))
    assert max(signals) > 1.0e-5


def test_all_published_rows_and_trajectory_endpoints():
    result = report()
    assert result == json.loads(Path("pivot/report.json").read_text())
    for name, start, n in [
        ("twins", 2351000, 48),
        ("pairs", 2352000, 64),
        ("scores", 2353000, 96),
    ]:
        rows = read(name)
        seeds = list(range(start, start + n))
        if name == "scores":
            seeds += list(range(2354000, 2354040)) + list(range(2355000, 2355032))
        assert [r["seed"] for r in rows] == seeds
    for r in read("pairs"):
        a, b = r["members"]
        assert a["theta"] - b["theta"] > 0.02
        assert r["hit"] == all(
            m.get("measured_path") == m["path"] and abs(m["theta"] - m["fit"]) <= 0.01
            for m in (a, b)
        )
    for r in read("scores"):
        mm = 1.0e3 * np.linalg.norm(np.subtract(r["goal"], r["final"]))
        assert r["hit"] == (r["state"] == "stop" and mm <= 1.0)
        if r["trace"]:
            assert np.isclose(r["error_mm"], mm)


def test_sensor_replay_does_not_import_simulator():
    subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys,pivot.replay; assert 'mujoco' not in sys.modules",
        ],
        check=True,
    )
