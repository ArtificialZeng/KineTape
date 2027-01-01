import json
from types import SimpleNamespace

import numpy as np
import pytest

from preload.bounds import late_count, witness
from preload.policy import WINDOW, bracket
from preload.report import BASE, historical, report, rows


def test_scalar_count_sharp_and_obstruction():
    for k in (1.012, 1.05, 1.12, 1.3, 1.9, 2.3):
        for lo, hi in ((0.17, 0.37), (0.19, 0.191), (0.21, 0.31)):
            n, stroke, a, b = late_count(lo, hi, k)
            points = np.array(list(witness(lo, hi, k)))
            assert len(points) == 2 * n + 2
            assert points.max() <= 40 + 1e-11 and points.min() >= -20 - 1e-11
            assert np.max(abs(points[-1] - 20)) <= 1 + 1e-10
            u, v = np.diff(points, axis=0).T
            np.testing.assert_allclose(v[::2], a * u[::2], atol=1e-11)
            np.testing.assert_allclose(v[1::2], b * u[1::2], atol=1e-11)
            assert -sum(u[1::2]) == pytest.approx(stroke)
            if n:
                assert (n - 1) * (a - b) * 60 < 19 - 21 * a
    with pytest.raises(ValueError):
        late_count(0.2, 0.4, 2.6)


def test_interval_covers_every_tick_and_corrects_the_release_frame():
    rng = np.random.default_rng(8925)
    data = rng.normal(0, 0.004, (3100, 8))
    beta = rng.normal(size=7) + 1j * rng.normal(size=7)
    p = 0.18 - 0.2j
    b, c = 0.26, 0.48
    k = SimpleNamespace(
        pickup=np.zeros(8),
        law=SimpleNamespace(cargo=beta),
        body=SimpleNamespace(delta=b * p),
    )
    est = SimpleNamespace(model=k, h=1 / b - 1, b=b * 1.31, c=c * 1.31)
    rad, spread = bracket(SimpleNamespace(obs=data), est, 3099)

    def V(x):
        return np.exp(1j * x[..., 0]) * (1 + x[..., 1:] @ beta)

    capture = data[WINDOW[0] : WINDOW[1] + 1]
    release = V(data[-40:].mean(0))
    end = V(rng.normal(0, 0.03, 8))
    physical = p * ((1 - c) * (release - V(capture)) + (1 - b) * (end - release))
    prediction = p * (1 - b) * (end - V(k.pickup))
    assert max(abs(physical - prediction)) == pytest.approx(rad)
    assert max(abs(capture[:, 0] - k.pickup[0])) == pytest.approx(spread)


def test_frozen_counts_pairing_and_commit_rules():
    d = rows()
    assert len({(r["seed"], r["layout"], r["kind"]) for r in d}) == 388
    table = json.loads((BASE / "report.json").read_text())
    assert json.loads(json.dumps(report(d))) == table
    past = list(historical([r for r in d if r["group"] == "receiver"]))
    assert max(r.get("minimum", 0) for r in past) == 13
    assert table["regular"]["complete"] == 29
    assert table["regular"]["quartets"] == 32
    for r in d:
        p = r["policy"]
        if r["score"]["success"]:
            assert len(r["events"]) == 2
            assert r["events"][0][0] == 1599 < r["event_ref"] < r["events"][1][0]
            assert p["yaw"] < 0.004
            assert p["checks"][-1][1] + p["radius"] < 0.00055
        if r["group"] == "early":
            assert r["event_ref"] == WINDOW[0]


def test_station_preserves_pose_and_generalized_momentum():
    import mujoco as mj

    from preload.plant import Station

    m = Station(1329, "light", 1, "far", 1.73)
    a, d = m.devices[0]
    d.qvel[:] = np.linspace(-0.4, 0.4, a.nv)
    m.tick = 1600

    def momentum():
        b, e = m.devices[m.loaded]
        mj.mj_forward(b, e)
        mat = np.empty((b.nv, b.nv))
        mj.mj_fullM(b, e, mat)
        return mat @ e.qvel

    before = momentum()
    m.exchange(True)
    np.testing.assert_allclose(momentum(), before, atol=1e-12)
    m.tick = m.at
    m.latch()
    np.testing.assert_allclose(momentum(), before, atol=1e-12)
    v = m.both[1].qvel.copy()
    m.exchange(False)
    np.testing.assert_array_equal(m.target[1].qvel, v)
    np.testing.assert_array_equal(m.target[1].qpos, m.both[1].qpos)
