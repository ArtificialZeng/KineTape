"""The scale law, physical interventions, indistinguishability and body denominators."""

import json
from pathlib import Path

import numpy as np
import pytest
from test_chord import exact

from chord.metric import inertia
from chord.world import build, predict
from drift.control import QUERY, SLEW
from drift.plant import Flight
from drift.report import ALL, SEVEN, summary
from drift.scale import rescale, zero_point
from drift.survey import LEG


@pytest.mark.parametrize("kind", ["off", "stale", "normal"])
def test_serial_free_world_is_invariant_at_a_different_scale(kind):
    r = Flight(22111, True, kind)
    model, z = exact(r)
    rng = np.random.default_rng(5219)
    u = rng.uniform(-0.34, 0.34, (140, 6))
    d = r.drives.copy()
    d[:, :3] /= r.modes[0][0].body_mass.sum()
    if kind == "off":
        d[3, :2] = 0.0
    if kind == "stale":
        u[18:, 3] = u[17, 3]
    alt, e = rescale(model, z, d, 3.7)
    assert np.linalg.norm(z - alt) > 0.1
    q = rng.normal(size=(20, 6))
    np.testing.assert_allclose(inertia(model, zero_point(model), q), 0.0, atol=3.0e-13)
    np.testing.assert_allclose(
        inertia(model, alt, q), 3.7 * inertia(model, z, q), atol=3.0e-13
    )
    start = rng.normal(size=6) * 0.2
    for x, y in zip(
        predict(build(model, z, d), u, start), predict(build(model, alt, e), u, start)
    ):
        np.testing.assert_allclose(x, y, atol=2.0e-12, rtol=2.0e-12)


def test_fork_rejects_serial_rescaling():
    r = Flight(22520, False, "normal")
    assert len(set(r.parent)) < 6
    with pytest.raises(ValueError):
        zero_point(exact(r)[0])


def test_stale_world_cannot_be_seen_until_its_reference_changes():
    r = Flight(25221, False, "normal")
    r.play(np.zeros((3 * LEG, r.n)))
    start = r.save()
    u = np.tile(np.linspace(-0.15, 0.16, 6), (SLEW + QUERY, 1))
    u[SLEW:, 1:] += 0.023
    responses = []
    for mode, port in [("normal", 0), ("stale", 0), ("stale", 3), ("off", 0)]:
        r.set_event(mode, port, 405)
        r.restore(start)
        x = r.step(u)
        end = np.column_stack(r.step(u[:120] + 0.026))
        responses.append((np.column_stack(x), end))
    normal, still, silent, off = responses
    np.testing.assert_array_equal(normal[0], still[0])
    np.testing.assert_array_equal(normal[0][:SLEW], silent[0][:SLEW])
    assert not np.array_equal(normal[1], still[1])
    assert not np.array_equal(normal[0], silent[0])
    assert not np.array_equal(normal[1], off[1])
    assert not np.array_equal(still[1], off[1])


def test_published_pairs_and_every_branch():
    here = Path(__file__).parents[1] / "drift"
    rows = json.loads((here / "scores.json").read_text())
    assert len(rows) == len({r["seed"] for r in rows}) == 96
    for r in rows:
        if not r["events"]:
            assert "invalid" in r
            continue
        assert r["identical"] and set(r["events"]) == set(ALL)
        seven = [r["events"][k] for k in SEVEN]
        assert len({e["ask"] for e in seven}) == 1
        assert sum(e["wait"]["correct"] for e in seven) <= 1
        for e in r["events"].values():
            assert e["use"] == ("move" if e["ask"] else "wait")
            for key in ("wait", "move", "ignore"):
                plan = e[key]
                assert plan["success"] == (plan.get("deg", float("inf")) <= 0.25)
    report = summary(rows)
    assert report["primary"]["adaptive"]["branches"] == 672
    assert report["all"]["adaptive"]["branches"] == 960
    assert (
        json.loads(json.dumps(report))
        == json.loads((here / "report.json").read_text())["combined"]
    )
