"""Offline tests. No Menagerie XML, assets or downloads needed."""

import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from nameless.cloud import match
from nameless.partial import solve, summary
from nameless.triangle import assemble, observe, unique_cover

DATA = Path(__file__).resolve().parents[1] / "nameless" / "data"


def example():
    rng = np.random.default_rng(1818)
    x = rng.normal(0, 0.1, (6, 3))
    q = np.array([[0.0], [0.31], [-0.48]])
    keep = [np.array(a) for a in ([0, 1, 3, 2], [5, 0, 1, 4], [3, 5, 4, 2])]
    clouds = [
        Rotation.from_rotvec([0.0, 0.0, 0.84 * u[0]]).apply(x[k])
        for u, k in zip(q, keep, strict=True)
    ]
    return x, clouds, q, keep


def test_no_shared_triangle():
    x, clouds, q, keep = example()
    b, ids, tip, kept, res, level = observe(clouds, q, np.zeros_like(q), 0, 0.0)
    np.testing.assert_allclose(b.gains, [0.84], atol=1e-10)
    assert (
        b.labels == [(0, 1, 0, "R")]
        and tip == 1
        and kept == 1
        and res < 1e-10
        and level == 0
    )
    a, d, e = [k[idx[0]] for k, idx in zip(keep, ids, strict=True)]
    assert (
        list(a[:2]) == list(d[:2])
        and list(e[:2]) == list(a[2:])
        and list(d[2:]) == list(e[2:])
    )
    np.testing.assert_allclose(
        b.forward(q[2])[0][tip],
        Rotation.from_rotvec([0.0, 0.0, 0.84 * q[2, 0]]).apply(x[0]),
        atol=1e-10,
    )
    assert np.array_equal(match(x, clouds[1], 1, 0)[0], keep[1])


def test_cover_and_ambiguity():
    assert unique_cover([(0, 1), (1, 2), (2, 3)], 4, "none") == [0, 2]
    for rows in [[(0, 1), (0, 1)], [(0,)]]:
        with pytest.raises(ValueError, match="reject"):
            unique_cover(rows, 2, "reject")
    with pytest.raises(ValueError, match="ambiguous"):
        assemble(np.zeros((3, 4, 3)), 1, 0.0)
    with pytest.raises(ValueError, match="visibility"):
        assemble(np.zeros((3, 3, 3)), 1, 0.0)


def test_replay_without_model():
    cases = [json.loads(s) for s in (DATA / "partial.jsonl").read_text().splitlines()]
    assert summary(cases) == json.loads((DATA / "partial.json").read_text())
    m = next(c["micro"] for c in cases if c["micro"]["passed"])
    result = solve(**m["packet"])
    np.testing.assert_array_equal(result["ids"], m["solution"]["ids"])
    np.testing.assert_allclose(result["table"], m["solution"]["table"], atol=2e-6)
    fail = next(c["micro"] for c in cases if "solution" not in c["micro"])
    with pytest.raises(ValueError, match=fail["stop"]):
        solve(**fail["packet"])
