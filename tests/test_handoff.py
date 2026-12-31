"""Paired accounting and prefix-only reproduction of the changed action."""

import json

import numpy as np

from handoff.replay import DATA, at_tick
from handoff.report import summarize


def test_paired():
    cases = [
        json.loads(line) for line in (DATA / "paired.jsonl").read_text().splitlines()
    ]
    result = summarize(cases)
    assert len(cases) == 48 and len(result["changed"]) == 4
    assert result["old"] == {"pass": 27, "failure": 2, "decline": 19}
    assert result["new"] == {"pass": 27, "failure": 0, "decline": 21}
    assert all(
        r["passed"] == r["previous"]["passed"] for r in cases if not r["changed"]
    )


def test_gate_uses_prefix():
    with np.load(DATA / "packets" / "96009.npz", allow_pickle=False) as p:
        early = at_tick(p, 1400, 5e-6)
        late = at_tick(p, 2160, 5e-6)
    assert not early["allow"] and late["allow"]
    np.testing.assert_allclose(
        [early["score"], late["score"]], [0.00096944, 0.00040459], rtol=1e-3
    )
