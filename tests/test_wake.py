from itertools import product

import numpy as np
import pytest

from wake.contact import pathfit
from wake.drive import fields, response
from wake.policy import common
from wake.report import floor, groups, rows


@pytest.mark.parametrize("a,b", list(product([0.16, 0.22], [0.31, 0.40])))
@pytest.mark.parametrize("layout", ["near", "far"])
def test_fixed_channel_floor(a, b, layout):
    pair = [{"theta": v, "layout": layout} for v in (a, b)]
    bound = floor(pair)
    assert bound > 1
    x, y = ((1 - t) if layout == "near" else (1 - t) / t for t in (a, b))
    optimum = 40 / (x + y)
    assert max(abs(x * optimum - 20), abs(y * optimum - 20)) == pytest.approx(bound)
    for z in np.linspace(0, 35, 400) + 0.3j:
        assert max(abs(x * z - 20), abs(y * z - 20)) >= bound - 1e-10


def test_unknown_drive_start_has_zero_prehistory():
    rng = np.random.default_rng(999)
    x = rng.normal(size=(400, 7))
    u = rng.normal(size=(400, 6))
    u2 = u.copy()
    u2[-12:] += 100
    np.testing.assert_allclose(
        fields(x, u)[-1][:, :20], fields(x, u2)[-1][:, :20], atol=1e-10
    )


@pytest.mark.parametrize("tip", [-1, 1, 3])
def test_path_from_complex_reaction(tip):
    from types import SimpleNamespace

    rng = np.random.default_rng(432)
    w = rng.normal(size=4) + 1j * rng.normal(size=4)
    e = SimpleNamespace(
        w=w,
        d=np.array([2.0, 5.0, 12.0, 35.0]),
        alpha=None,
        parent=np.array([-1, 0, 1, 2]),
    )
    F = rng.normal(size=(141, 5)) + 1j * rng.normal(size=(141, 5))
    k = w * np.where(np.arange(4) <= tip, -e.d, 3.0)
    dl = (0.03 + 0.01j) * k
    dz = 0.007 * k.conj()[:, None] * k
    y = -response(F, dl, dz)
    err, estimated, *_ = pathfit(e, F, y)
    assert estimated == tip and err < 1e-7


def test_common_correction_maximin():
    assert common(2 + 1j, -2 - 1j) == pytest.approx(0)
    assert common(2 + 1j, 2 + 1j) == 2 + 1j
    rng = np.random.default_rng(99)
    for _ in range(45):
        a, b = rng.normal(size=2) + 1j * rng.normal(size=2)
        p = common(a, b)
        z = np.linspace(a, b, 40)
        gain = abs(z) ** 2 - abs(z - p) ** 2
        assert min(gain) == pytest.approx(abs(p) ** 2, abs=1e-12)
        competitors = rng.normal(size=40) + 1j * rng.normal(size=40)
        worst = np.minimum(
            abs(a) ** 2 - abs(a - competitors) ** 2,
            abs(b) ** 2 - abs(b - competitors) ** 2,
        )
        assert max(worst) <= abs(p) ** 2 + 1e-10


def test_quartet_membership_and_channel_exclusion():
    units = groups(rows())
    assert sum(len(g) == 1 for g in units) == 52
    assert sum(len(g) == 4 for g in units) == 52
    for unit in units:
        if len(unit) == 4:
            assert {(r["layout"], r["kind"]) for r in unit} == set(
                product(["near", "far"], ["light", "heavy"])
            )
            assert len({tuple(r["goal"]) for r in unit}) == 1
        for r in unit:
            a = r["wake"]
            assert a["acc"] in (1598, 1998)
            if a["reads"]:
                assert a["acc"] == 1598 and a["choice"] == "switch"
            if a["acc"] == 1998:
                assert a["choice"] == "burst" and a["reads"] == 0


def test_adaptive_commands_preserve_the_wrong_channel_ambiguities():
    pytest.importorskip("mujoco")
    from wake.plant import Quartet

    # Off-protocol commands and seeds. No sharing or rounding of physical observations.
    models = [
        Quartet(843, k, 1, l) for l in ("near", "far") for k in ("light", "heavy")
    ]
    rng = np.random.default_rng(12)
    n = models[0].n
    state = [np.zeros(n) for _ in models]
    peak = 0.0
    for _ in range(28):
        ref = rng.uniform(-0.03, 0.03, size=(120, n))
        records = []
        for j, m in enumerate(models):
            x, a = m.observe(ref - state[j] * 0.1)
            state[j] = x[-1, 1:]
            _, _, poses, cargo = m.record[-1]
            v = (cargo - m.sensor(poses, cargo)) * np.exp(-1j * poses[:, 0])
            records.append((x, a, v, cargo))
        if not models[0].loaded:
            for x, a, _, _ in records[1:]:
                np.testing.assert_allclose(records[0][0], x, rtol=0, atol=1e-9)
                np.testing.assert_allclose(records[0][1], a, rtol=0, atol=2e-4)
        for i in (0, 2):
            x, a, v, p = records[i]
            y, b, w, q = records[i + 1]
            np.testing.assert_allclose(x, y, rtol=0, atol=1e-9)
            if i == 0:
                np.testing.assert_allclose(v, w, rtol=0, atol=1e-10)
            else:
                np.testing.assert_allclose(a, b, rtol=0, atol=2e-4)
            if models[0].tick > models[0].at + 120:

                def gain(m, i=i):
                    return (1 - m.theta) if i == 0 else (1 - m.theta) / m.theta

                delta = p - models[i].start
                other = q - models[i + 1].start
                peak = max(peak, max(abs(delta - other)))
                np.testing.assert_allclose(
                    delta / gain(models[i]), other / gain(models[i + 1]), atol=2e-8
                )
    assert peak > 0.001
