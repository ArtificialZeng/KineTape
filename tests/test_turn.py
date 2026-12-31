"""Verify information requirements, plane factorization and no hidden data replay."""

import json

import numpy as np
from scipy.spatial.transform import Rotation

from turn.control import complete, measure, plan, rot, segments, unit
from turn.report import DATA, read, summary


def test_two_directions_are_not_a_whole_inertia():
    J = np.array([[0.04, 0.002, 0.003], [0.002, 0.05, 0.001], [0.003, 0.001, 0.03]])
    A = np.array([[1.0, 1.0], [0.0, 0.8], [0.0, 0.0]])
    est, (lo, hi) = complete(A, J @ A, np.eye(3))
    assert lo < J[2, 2] < hi
    np.testing.assert_allclose(est @ A, J @ A, atol=1e-13)
    for q in (lo, hi):
        K = est.copy()
        K[2, 2] = q
        S = 0.5 * np.trace(K) * np.eye(3) - K
        assert abs(np.linalg.eigvalsh(S)[0]) < 1e-12
        np.testing.assert_allclose(K @ A, J @ A, atol=1e-13)
    assert hi - lo > 0.03


def test_goal_rotation_about_unmeasured_normal():
    Q = Rotation.from_rotvec([0.4, 0.2, 0.7]).as_matrix()
    for angle in (0.001, np.pi / 2, np.pi, -2.0):
        target = rot(angle * Q[:, 2])
        R = np.eye(3)
        for phi, a, _ in segments(R, target, Q, True):
            assert abs(Q[:, 2] @ a) < 1e-12
            R = R @ rot(a * phi)
        np.testing.assert_allclose(R, target, atol=1e-12)


def test_invalid_direct_command_and_invariant_composed_command():
    axis = unit(np.array([1.0, 2.0, 3.0]))
    info = (
        1.0,
        np.array([0.01, -0.04, 0.03]),
        np.eye(3),
        np.diag([0.02, 0.019, 0.017]),
        np.eye(3),
        [0.01, 0.025],
        2,
    )
    other = (*info[:3], np.diag([0.02, 0.019, 0.024]), *info[4:])
    g = np.array([0.2, -0.11, 0.13])
    for use_plane in [True, False]:
        a, _ = plan(info, g, rot(axis * 2.0), use_plane)
        b, _ = plan(other, g, rot(axis * 2.0), use_plane)
        if use_plane:
            np.testing.assert_allclose(a, b, atol=1e-10)
        else:
            assert np.max(abs(a - b)) > 0.001


def test_sensor_packets_and_decision_counts():
    rows = read()
    assert [r["seed"] for r in rows] == list(range(104000, 104048))
    assert summary(rows) == json.loads((DATA / "summary.json").read_text())
    for i in (0, 6, 12, 36):
        r = rows[i]
        commands = iter(r["first"])
        observations = iter(r["observed"])

        def step(u, read, commands=commands, observations=observations):
            logged, flag = next(commands)
            assert flag == read
            np.testing.assert_allclose(u, logged, atol=1e-10)
            if read:
                return np.split(np.array(next(observations)), 2)

        x, R = map(np.array, (r["goal"], r["target"]))
        info = measure(np.array(r["hold"]), x, R, step)
        assert next(commands, None) is None and next(observations, None) is None
        assert info[-1] == r["count"]
        u, diag = plan(info, x, R)
        assert u.shape == (2150, 6) and diag["target_error"] < 1e-10
        if r["count"] == 2:
            assert diag["radius"] < 1e-10
            assert info[-2][0] < r["hidden"] < info[-2][1]
