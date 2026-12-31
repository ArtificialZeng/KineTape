"""No full trajectory replays. Test the mathematical and measurement interfaces."""

import json
from itertools import product

import numpy as np
import pytest

from glide.drive import DT
from ripple.bench import Plant
from ripple.intervals import exhaustive, intervals, queries
from ripple.margin import obstruction
from ripple.metric import metric, quotient
from ripple.score import ROOT, load, summary


def test_drive_api_is_disabled():
    with pytest.raises(AssertionError, match="ideal drives"):
        Plant.driven(None)


def test_dense_motion_constant_inertia():
    rng = np.random.default_rng(285)
    m = np.array([[1.0, 0.0, 0.14], [0.0, 0.62, 0.11], [0.14, 0.11, 1.5]])
    q = rng.normal(size=(321, 3)) * 0.00003
    v = np.diff(q, axis=0) / DT
    u = np.zeros((320, 3))
    u[1:] = np.diff(v, axis=0) @ m / DT + 0.2 * v[:-1] + [1.0, 2.0, 3.0]
    _, meas, _ = metric(q, u)
    np.testing.assert_allclose(meas, np.tile(m, (2, 1, 1)), atol=1.0e-10)
    assert m[0, 1] == 0 and np.linalg.inv(m)[0, 1] != 0


def test_query_count_and_record_ambiguity():
    side = np.array([[0, 1, 0], [1, 0, 0], [0, 0, 0]], bool)
    cross = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]])
    _, lo, hi = intervals(side, cross)
    np.testing.assert_array_equal(lo, [1, 1, 2])
    np.testing.assert_array_equal(hi, [2, 2, 4])
    np.testing.assert_array_equal(queries(side, cross, 2), [2])
    assert len(queries(side, cross, 0)) == 0
    cross[0, 3] = 1
    with pytest.raises(ValueError):
        intervals(side, cross)
    assert exhaustive() == (108, 9168, 7344)


def test_route_must_stay_in_one_view():
    s = np.zeros((2, 5, 5))
    s[0, 1, 2] = s[0, 2, 1] = 2.0
    s[1, 2, 4] = s[1, 4, 2] = 3.0
    s[1, 1, 4] = s[1, 4, 1] = 0.6
    np.testing.assert_array_equal(obstruction(s, [0, 4], 1), [0.6, 3.0, 0.0])
    for k in range(2):
        for delta in (-0.39, 0.0, 0.41):
            scores = np.maximum(s + delta, 0.0)
            blocked = np.logical_or.reduce(
                [quotient(view, [0, 4])[1] > k for view in scores]
            )
            np.testing.assert_array_equal(obstruction(scores, [0, 4], k) > 1.0, blocked)


def test_archived_gates_and_allocations():
    ds = load()
    assert [d["seed"] for d in ds] == [
        114000 + 5 * i + j for i, j in product((0, 1, 2, 3, 4, 6, 7), range(5))
    ]
    s = summary(ds)
    assert s == json.loads((ROOT / "scores.json").read_text())
    a = json.loads((ROOT / "audit.json").read_text())
    assert a["reaches"] == len(ds)
    assert len(a["margins"]) == len(ds) - 1
    radii = {d["seed"]: d for d in a["margins"]}
    for d in ds:
        assert all(not step.get("switch") for step in d["reach"][:-1])
        assert d["reach"][-1]["switch"] or d["reach"][-1]["step"] == 56
        if "versions" not in d:
            assert d["failure"] == "unreachable level pose"
            continue
        risk = np.asarray(radii[d["seed"]]["risk"])
        expected = np.all(np.asarray(d["versions"]) <= d["k"], axis=0)
        np.testing.assert_array_equal(risk <= 1.0, expected)
        np.testing.assert_array_equal(np.array(d["off"])[expected], d["active"])
        assert len(d["active"]) == len(d["shuffle"]) == len(d["weak"])
    assert any(r["tree"] and not r["order"] for r in s["results"])
    assert any(not r["tree"] and r["cut"]["joint"] for r in s["results"])
