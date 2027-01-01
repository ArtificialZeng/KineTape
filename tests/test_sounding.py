import mujoco as mj
import numpy as np
import pytest

from catfall.motion import HZ, sweep
from sounding.plant import Robot
from sounding.policy import discover, pose, ray, resolve, strength
from spindle.policy import Wait


def test_fixed_sensor_does_not_break_the_far_chain_ambiguity():
    robots = [Robot(23, kind, placement="far") for kind in ("light", "heavy")]
    obs = [None, None]
    for start in range(0, 3200, 80):
        for j, sim in enumerate(robots):
            u = sweep(sim.n)[start : start + 80].copy()
            if start:
                y, a = obs[j]
                u += 0.02 * np.sin(y[-1, 1:]) + 0.005 * np.tanh(a[-1].real / 100.0)
            obs[j] = sim.observe(u)
        np.testing.assert_allclose(obs[0][0], obs[1][0], atol=5.0e-9, rtol=0.0)
        np.testing.assert_allclose(obs[0][1], obs[1][1], atol=2.0e-5, rtol=0.0)
    first, second = robots
    assert first.loaded and second.loaded
    assert abs(first.p - second.p) > 0.04
    np.testing.assert_allclose(first.theta * first.p, second.theta * second.p)
    x, y = [r.record[-1][-1][-1] - r.start for r in robots]
    h, k = [1 / r.theta - 1 for r in robots]
    assert abs(x / h - y / k) < 1.0e-6
    d = 0.020
    assert max(abs(x - d), abs(y - d)) >= d * abs(h - k) / (h + k) - 1.0e-6


@pytest.mark.parametrize(
    "kind,site", [("tree", "any"), ("light", "side"), ("heavy", "far")]
)
def test_discovery_and_physical_readout(kind, site):
    m = Robot(76, kind, placement=site, range_sd=0.0)
    history, k = discover(m.n, m.goal, m.observe)
    assert k is not None
    assert history[-1]["event"] == m.at - 1
    assert k.body.site == m.site
    np.testing.assert_array_equal(k.body.parent, m.parent)
    assert (k.body.h is None) == (site == "far")
    if k.body.h is None:
        q = pose(k)
        assert strength(*ray(k, q)) > 0
        last = m.move(np.tile(q, (2 * HZ, 1)))[-1]
    else:
        last = k.last
    _, _, x, cargo = m.record[-1]
    local = m.sensor(x[-1:], cargo[-1:])[0]
    distance = m.ping()
    np.testing.assert_allclose(distance, abs(local - cargo[-1]), atol=1.0e-10)
    with pytest.raises(ValueError):
        m.ping()
    h = k.body.h if k.body.h is not None else resolve(*ray(k, last[1:]), distance)
    assert abs(1 / (1 + h) - m.theta) < 0.003
    v, mass = k.body.physical(k.law.cargo, h)
    assert max(abs(v - m.v)) < 0.006
    assert max(abs(mass - m.mass / m.load)) < 0.03


def test_sensor_point_tracks_independent_mujoco_body_positions():
    m = Robot(54, "heavy", placement="far")
    for chunk in np.array_split(sweep(m.n)[:3000], 9):
        m.observe(chunk)
        model, data = m.devices[m.loaded]
        mj.mj_forward(model, data)
        body_id = model.jnt_bodyid[model.joint(f"j{m.site}").id]
        rotation = data.xmat[body_id].reshape(3, 3)[:2, :2]
        point = data.xpos[body_id, :2] + rotation @ np.array(
            [m.offset.real, m.offset.imag]
        )
        _, _, x, world = m.record[-1]
        np.testing.assert_allclose(
            complex(*point), m.sensor(x, world)[-1], atol=1.0e-12
        )


def test_folded_range_and_minimum_sensitivity():
    with pytest.raises(Wait, match="ambiguous"):
        resolve(1.0, 2.0 + 1j, np.sqrt(2.0))
    u = 0.05 + 0.024j
    v = -0.10 + 0.013j
    h = np.linspace(0.0, 4.0, 201)
    raw = abs(h * u - v)
    lower = strength(u, v)
    assert lower > 0 and min(np.diff(raw) / np.diff(h)) >= lower
    for i in [1, 30, 100]:
        assert resolve(u, v, raw[i]) == pytest.approx(h[i])


def test_moving_only_the_package_changes_observability():
    far = Robot(65, "light", placement="far")
    side = Robot(65, "light", placement="side")
    y, x = far.observe(sweep(far.n)[:3600])
    z, w = side.observe(sweep(side.n)[:3600])
    np.testing.assert_array_equal(y, z)
    assert np.linalg.norm(x - w) > 1.0
    assert far.theta == side.theta and far.at == side.at and far.goal == side.goal


def test_necessary_radius_for_bounded_error():
    d, tau, eta = 20.0, 1.0, 4.0
    h = 3.0
    h_alt = h * (d - tau) / (d + tau)
    bound = eta * (d + tau) / tau
    assert bound == 84.0
    assert d * (h - h_alt) / (h + h_alt) == pytest.approx(tau)
    assert (h - h_alt) * bound / h == pytest.approx(2 * eta)
    for a in np.linspace(-3.0, 3.0, 11):
        u = 0.99 * bound / h * np.exp(1j * a)
        v = 23.0 + 45j
        assert abs(abs(h * u - v) - abs(h_alt * u - v)) < 2 * eta


def test_counterfactual_design_and_accounting():
    from sounding.report import report, rows

    data = rows()
    assert len(data) == 320 and len({r["seed"] for r in data}) == 128
    unique = {(r["seed"], r["kind"]) for r in data}
    assert len(unique) == 192
    for seed, kind in unique:
        if kind == "tree":
            continue
        a, b = [r for r in data if (r["seed"], r["kind"]) == (seed, kind)]
        for key in (
            "event",
            "theta",
            "delta",
            "mass",
            "parent",
            "offset",
            "v",
            "goal",
            "turn",
        ):
            assert a[key] == b[key]
        assert a["site"] != b["site"]
        assert a["active"]["queries"] == 1 and b["active"]["queries"] == 0
    summary = report()["far_both_noise_levels"]
    assert summary["draws"] == 64
    assert summary["unequal"] == 0
    assert summary["no_range_bound"]["min"] > 0.0046
    assert summary["active"]["success"] == 61


def test_documented_bias_draw_and_matched_placement_replay():
    import json

    from sounding.report import ROOT

    audit = json.loads((ROOT / "bias-check.json").read_text())
    assert audit["changes_in_drawn_bias"] == 128
    assert audit["matching_gate_and_structure"] == 128
    assert audit["max_target_difference"] < 1.0e-8
    assert audit["max_command_difference"] < 1.0e-5
