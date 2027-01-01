import mujoco as mj
import numpy as np
import pytest

from keel.angle import coefficients, envelope, turn
from keel.design import alternatives
from keel.transport import home, move, skew
from plumb.algebra import Frame
from plumb.rig import Machine


def exact(r):
    a = r.path
    w = r.W[a]
    p = r.V[a] + np.cross(w, r.home)
    return Frame(w, p, np.array([0.0, 0.0, 1.0]), None, r.mass, a, 0, 0, 0, None)


def composite(r):
    m = r.full
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    out = []
    for i in r.path:
        root = m.jnt_bodyid[np.nonzero(r.map[:, i])[0][0]]
        C = np.zeros((6, 6))
        for j in range(1, m.nbody):
            k = j
            while k and k != root:
                k = m.body_parentid[k]
            if not k:
                continue
            P = skew(d.xipos[j] - r.home)
            R = d.ximat[j].reshape(3, 3)
            A = np.c_[np.eye(3), -P]
            C += m.body_mass[j] * A.T @ A
            C[3:, 3:] += R @ np.diag(m.body_inertia[j]) @ R.T
        out.append([C[0, 0], C[5, 1], C[3, 2], C[4, 0], *C[3:, 3:][np.triu_indices(3)]])
    return np.array(out)


def sensor(r, q):
    m = r.full
    d = mj.MjData(m)
    d.qpos[:] = r.map[:, r.path] @ q
    mj.mj_forward(m, d)
    M = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, M)
    A = r.map[:, r.path]
    return np.c_[A.T @ M @ A, A.T @ d.qfrc_bias / 9.81]


@pytest.mark.parametrize("seed", range(12000, 12006))
def test_transport(seed):
    r = Machine(seed, 6 + seed % 5)
    f = exact(r)
    C = composite(r)
    g = np.zeros(len(f.W))
    q = np.random.default_rng(27 + seed).uniform(-0.7, 0.7, g.shape)
    y = sensor(r, g)
    u, v, x, t = home(f)
    for k, col in enumerate(C):
        dx = np.eye(len(g))[k] * 1e-5
        D = (sensor(r, dx) - sensor(r, -dx)) / 2e-5
        np.testing.assert_allclose(col @ u[k, :, : k + 1], y[: k + 1, k], atol=1e-12)
        np.testing.assert_allclose(col @ x[k], y[k, -1], atol=1e-12)
        np.testing.assert_allclose(col @ t[k, :, : k + 1], D[: k + 1, -1], atol=1e-8)
        np.testing.assert_allclose(
            np.einsum("b,bij->ij", col, v[k, :, : k + 1, : k + 1]),
            D[: k + 1, : k + 1],
            atol=1e-8,
        )
    pred = np.einsum("kb,kbij->ij", C, move(f, q))

    np.testing.assert_allclose(pred + y, sensor(r, q), atol=1.0e-12, rtol=0)


def test_angle_uses_only_scaled_coupling_column():
    seen = {2: 0, 3: 0}
    for seed in range(12000, 12006):
        r = Machine(seed, 6 + seed % 5)
        n = len(r.path)
        rng = np.random.default_rng(seed)
        for k, j in enumerate(r.path):
            if k == 0 or r.kind[j] == 1:
                continue
            w = np.linalg.norm(r.W[j])
            screw = r.kind[j] == 3
            q = rng.uniform(-0.6, 0.6, n)
            gain = rng.uniform(0.45, 1.3, k)
            Y = []
            for i in range(6 if screw else 4):
                # A fixed row scale can be different for every motor.
                Y.append(sensor(r, q)[:k, k] * gain)
                q[k] += 0.52
            d = 2.0 - 2.0 * np.cos(0.52 * w)
            a, b, c = coefficients(Y, screw)
            np.testing.assert_allclose(a + d * b + d * d * c, 0.0, atol=4.0e-14)
            # Add deterministic perturbations bounded *per observed vector*.
            eps = 1e-7
            noise = rng.normal(size=np.shape(Y))
            noise *= eps / np.linalg.norm(noise, axis=1)[:, None]
            hull = envelope(np.array(Y) + noise, 0.52, eps, screw)
            assert hull and hull[0] <= w <= hull[1]
            cmd, worst, passed = turn(hull, 0.34, 0.002)
            assert abs(cmd * w - 0.34) <= worst + 1e-14
            if passed:
                assert abs(cmd * w - 0.34) <= 0.002 + 1.0e-14
            seen[r.kind[j]] += 1
    assert min(seen.values()) >= 1


def test_constant_signal_cannot_authorize_turn():
    hull = envelope(np.zeros((4, 2)), 0.5, 1.0e-8)
    np.testing.assert_allclose(hull, (0.0, np.pi), rtol=0, atol=1e-15)
    assert not turn(hull, 0.2, 0.01)[-1]
    assert envelope([0, 0, 0, 1], 0.5, 1.0e-6) is None
    assert turn(None, 0.1, 0.02) is None


def test_identical_local_matrices_different_finite_move():
    def M(x, l):
        a = 1.25 - l
        arm = 1.5 - a
        base = 4.5 - (1 + a + 2 * l)
        return np.array(
            [
                [base + 1 + a + 2 * l * np.cos(x), a + l * np.cos(x)],
                [a + l * np.cos(x), a + arm],
            ]
        )

    np.testing.assert_allclose(M(0, 0.25), M(0, 0.50))
    for l in [0.25, 0.50]:
        np.testing.assert_array_equal(M(0.001, l), M(-0.001, l))
    assert np.linalg.norm(M(0.5, 0.25) - M(0.5, 0.50)) > 0.05


def test_equal_excursion_lengths():
    from types import SimpleNamespace

    f = exact(Machine(12000, 8))
    q = np.linspace(-0.17, 0.15, max(f.order) + 1)
    p = SimpleNamespace(
        model=SimpleNamespace(o=f.order), estimate=SimpleNamespace(f=f), q=q
    )
    choices = alternatives(p)
    for point in [0.0, q[f.order]]:
        lengths = np.linalg.norm(choices - point, axis=1)
        np.testing.assert_allclose(lengths, lengths[0], atol=1e-12)
    np.testing.assert_allclose(
        (choices - 0.5 * q[f.order]) @ (f.P @ f.up), 0, atol=1e-12
    )


def test_quartet_extreme_errors_and_minimax_turn():
    from itertools import product

    from keel.turn import interval, stroke

    h = 0.3
    for gain in [0.0, 0.7, 0.87, 1.2]:
        for phase in [0.0, 0.53, 2.9]:
            ideal = np.sin(gain * np.arange(4) * h + phase) - 0.8
            for signs in product([-1.0, 1.0], repeat=4):
                e = 0.0002
                lo, hi = interval(ideal + e * np.array(signs), h, e + 1.0e-11, 0.0, 1.2)
                assert lo <= gain <= hi
    stops = stroke([0, 1], [0.0001, 1], 1.5, 0.0001, lambda *_: None)
    assert stops["reason"] == "support"
    flat = stroke([0, 1], [1.0, 1], 1.5, 0.0001, lambda *_: 0.93)
    assert flat["reason"] == "uncertain"
    for gain in [0.65, 0.95, 1.17]:
        turn_result = stroke(
            [0, 1],
            [2.0, 1.0],
            1.4,
            0.00001,
            lambda k, q, gain=gain: 2.0 + np.sin(q * gain),
        )
        assert turn_result["reason"] == "commit"
        assert (
            abs(turn_result["end"] * gain - 1.4) <= turn_result["bound"] <= np.pi / 360
        )


def test_replay_all_published_strokes():
    import json
    from pathlib import Path

    from keel.turn import stroke

    cases = json.loads(
        (Path(__file__).resolve().parents[1] / "keel" / "strokes.json").read_text()
    )
    for case in cases:
        for row in case["cases"]:
            samples = iter(row["track"])

            def read(k, q, row=row, samples=samples):
                old = next(samples)
                assert row["port"] == k and abs(q - old[0]) < 1.0e-12
                return old[1]

            pred = stroke(
                row["before"],
                row["after"],
                np.deg2rad(case["goal_deg"]),
                row["eps"],
                read,
            )
            assert pred["reason"] == row["reason"]
            assert abs(pred["end"] - row["end"]) < 1.0e-8
            assert len(pred["track"]) == len(row["track"])
            if pred["reason"] == "commit":
                assert (
                    abs(np.degrees(pred["end"] * row["rate"]) - case["goal_deg"])
                    <= np.degrees(pred["bound"]) + 1.0e-9
                )


def test_cubic_contrast_eliminates_acceleration_and_drag():
    from itertools import product

    from keel.rate import compatible

    rng = np.random.default_rng(50712)
    v = rng.uniform(0.6, 1.4, 6)
    a = rng.uniform(-6.0, 6.0, 6)
    h = 0.189
    for rate in [0.0, 0.83, 1.195]:
        y = 2.17 * np.cos(np.arange(6) * h * rate + 0.4) + 1.7 * v + 3.8 * a - 0.55
        for signs in product([-1, 1], repeat=6):
            Y = np.column_stack((y + 0.0001 * np.array(signs), v, a))
            lo, hi = compatible(Y, h, 0.0001, 0.0, 1.2)
            assert lo <= rate <= hi
    # Rank deficiency contains no information in the cubic test.
    lo, hi = compatible(np.zeros((6, 3)), h, 1.0e-5, 0.0, 1.2)
    assert (lo, hi) == (0.0, 1.2)
