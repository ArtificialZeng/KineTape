"""Physical invariants and evidence audit, with no new benchmark rollouts."""

import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from pivot.geometry import motion
from skate.changes import dictionary, recover
from skate.identify import axis
from skate.policy import missing
from skate.report import arm, read, report
from skate.summary import rows, summary
from skate.watch import forecast
from weave.identify import matvec


def test_serial_worst_holder_and_side_branch():
    rng = np.random.default_rng(451)
    n = 6
    q = rng.normal(0, 0.28, (400, n))
    R = Rotation.random(len(q), random_state=rng)
    free = q, R.as_quat(scalar_first=True), rng.normal(size=(len(q), 3))
    w = Rotation.random(n, random_state=rng).apply([0.0, 1.0, 0.0])
    h = np.cross(w, rng.normal(size=w.shape))
    serial = np.arange(-1, n - 1)
    model = serial, np.zeros(3), h, w
    assert missing(model, free) < 1.0e-12
    serial[1] = -1
    signal = missing(model, free)
    assert signal > 0.01
    h[0] *= 1.0e-8
    assert missing(model, free) < 1.0e-6


def test_guide_sign_and_unreported_point():
    rng = np.random.default_rng(3128)
    normal = np.array([2.0, -2.0, 1.0]) / 3.0
    point = rng.normal(0, 0.15, 3)
    T = np.arange(1200) * 0.002
    rot = Rotation.from_rotvec(
        0.12 * np.column_stack([1 - np.cos(k * T) for k in [4, 8, 14]])
    )
    R = rot.as_matrix()
    model = (
        np.array([-1]),
        np.ones(3) * 0.05,
        np.array([[0.05, 0.02, 0.0]]),
        np.array([[0.0, 0.0, 1.0]]),
    )
    q = 0.12 * (1 - np.cos(11 * T))[:, None]
    Q, ell, _ = motion(model, q, R)
    D = matvec(Q, ell).sum(1)
    d = model[1] - D + ((D - model[1] - (R @ point - point)) @ normal)[:, None] * normal
    # Invert the exact interval integration convention for a synthetic record.
    v = np.zeros_like(d)
    for i in range(1, len(T)):
        v[i] = 2 * (d[i] - d[i - 1]) / 0.002 - v[i - 1]
    dv = np.diff(v, axis=0, append=v[-1:])
    raw = q, rot.as_quat(scalar_first=True), matvec(R.swapaxes(1, 2), dv) / 0.002
    p, m, _, end = axis(model, raw, np.zeros(3))
    np.testing.assert_allclose(p, point, atol=1.0e-10)
    np.testing.assert_allclose(np.outer(m, m), np.outer(normal, normal), atol=1.0e-10)
    np.testing.assert_allclose(R[-1] @ end, m, atol=1.0e-12)


def test_dynamic_columns_agree_with_forward_difference():
    rng = np.random.default_rng(7128)
    w = np.eye(3)
    model = (np.array([-1, 0, 1]), np.zeros(3), np.roll(w, 1, axis=0), w)
    n = 620
    geo = [rng.normal(size=(3, 3))]
    raw = (
        rng.normal(0, 0.01, (n, 3)),
        np.tile([1.0, 0.0, 0.0, 0.0], (n, 1)),
        np.zeros((n, 3)),
    )
    spring = (26.0, 411.0, 123.0, 0.012, None)
    body = (0.0, 0.26, [0, 1, 2], np.ones(3) * 0.12, w[2], 0.0, None)

    def pred(events):
        return forecast(model, geo, raw, np.zeros(3), body, spring, np.zeros(3), events)

    t = np.array([226, 353, 425])
    weights = np.array([0.002, 0.006, 0.003])
    baseline, a, _ = pred([])
    altered, _, _ = pred(list(zip(t, weights)))
    e = baseline - altered
    np.testing.assert_allclose(
        dictionary(a, 0.26, 26.0, 411.0, t) @ weights,
        (e[18:] + e[:-18] - 2 * e[9:-9]).ravel(),
        atol=1.0e-12,
    )


def test_signed_multiscale_recovery_and_no_signal():
    n = 960
    a = np.tile([1.0, 0.0, 0.0], (n, 1))
    t = np.arange(n)
    for sign in [1.0, -1.0, 0.0]:
        y = np.zeros_like(a)
        push = (
            sum(np.clip(t - j + 0.5, 0.0, 1.0) for j in [653, 686, 719, 752, 785])
            * sign
            * 0.002
        )
        for j in range(1, n - 1):
            y[j + 1] = (
                (2 - 0.0016) * y[j]
                - (1 - 0.03) * y[j - 1]
                + 0.2 * 0.0016 * push[j] * a[j]
            ) / 1.03
        change = recover(y, a, 505, (30.0, 400.0), 0.2)
        assert abs(sum(v for _, v in change) - sign * 0.01) < 0.0006


def test_every_outcome_and_shared_prefix():
    cases = read() + rows()
    assert len({r["seed"] for r in cases}) == 384
    for r in cases:
        primary = "adaptive" if "adaptive" in r else "cone"
        for key in [primary, "pivot", "frozen", "always", "never", "step"]:
            if key not in r:
                continue
            x = arm(r, key)
            if "mm" in x:
                assert len(x["hold"]) == 21 and max(x["hold"]) == x["mm"]
                assert np.isclose(x["at_stop"], x["hold"][0])
                np.testing.assert_allclose(
                    x["hold"][1:], x["distances"][-20:], atol=1.0e-5
                )
                if "sample_ticks" in x:
                    assert len(x["sample_ticks"]) == len(x["distances"])
                    assert (
                        x["sample_ticks"][-1] == round(x["trace"][-1][0] / 0.002) + 100
                    )
                if (
                    "sample_ticks" not in x
                    or x["sample_ticks"][-1] - x["sample_ticks"][-21] == 100
                ):
                    assert np.isclose(x["mm"], max(x["distances"][-21:]), atol=1.0e-5)
            assert x["hit"] == (x["state"] == "stop" and x["mm"] <= 1)
            if key in ("step", "frozen") and "mm" in x:
                cut = x["second"] - r.get("lag", r.get("ticks", [None])[0]) + 455
                count = (
                    np.searchsorted(x["sample_ticks"], cut, side="right")
                    if "sample_ticks" in x
                    else cut // 5
                )
                assert r[primary]["distances"][:count] == x["distances"][:count]
    assert report() == json.loads(Path("skate/report.json").read_text())
    assert summary() == json.loads(Path("skate/summary.json").read_text())


def test_independent_twins_and_policy_boundary():
    witnesses = json.loads(Path("skate/witness.json").read_text())
    assert len(witnesses) == 48
    for r in witnesses:
        assert r["max_gap"] > 1.0e-5
        assert all(
            x["relative_error"] < 0.01 and x["moment"] > 1.0e-5 for x in r["members"]
        )
    subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys,skate.replay; assert 'mujoco' not in sys.modules",
        ],
        check=True,
    )
