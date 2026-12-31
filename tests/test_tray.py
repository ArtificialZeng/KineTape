"""Contact timing, causal replay, archived bounds and control comparisons."""

import json

import numpy as np
import pytest

from tray.compare import ROOT, summary
from tray.moving import decide
from tray.replay import replay
from tray.report import DATA, load, summarize
from tray.verify import check, verify
from tray.watch import CLOCK
from tray.watch import replay as watch_replay


def test_distinguish_position_from_fully_identified_inertia():
    # Static mass, horizontal center and a redundant row. No information on
    # height or rotational inertia, but the decision is still possible.
    X = np.eye(10)[[0, 1, 2, 1]] * 10
    y = np.array([10.0, 0.25, -0.18, 0.25])
    origin = np.array([0.025, -0.018])
    assert decide(X, y, origin).status == "keep"
    assert decide(X, y, np.zeros(2)).status == "correct"
    assert decide(X[:2], y[:2], origin).status == "ambiguous"
    y[3] += 0.08
    assert decide(X, y, origin).status == "inconsistent"


def test_first_decision_from_noisy_packets_without_plant():
    rows = load()
    r = next(r for r in rows if r["seed"] == 108002 and r["kick"])
    with np.load(DATA / "packets/108002.npz", allow_pickle=False) as f:
        assert not {"model", "truth", "mass", "hit_time", "mu"} & set(f.files)
        # Remove even the evaluator's later, fixed-clock comparison input.
        packet = {k: f[k] for k in f if not k.endswith(("q6", "u6"))}
        decisions, plan = replay(packet, 1)
    assert [h.status for h in decisions] == [h["status"] for h in r["checks"]]
    assert decisions[-1].status == "correct" and len(decisions) > 1
    assert np.isfinite(plan.u).all()


def test_late_change_identical_history_before_unseen_force():
    rows = load(ROOT)
    quiet, _, late = rows[:3]
    with np.load(ROOT / "packets/109000.npz", allow_pickle=False) as f:
        for key in ("q", "u"):
            np.testing.assert_array_equal(
                f["late_" + key][:2300], f["quiet_" + key][:2300]
            )
        history = watch_replay(f, "late")
    assert len(history) == len(CLOCK)
    assert [v["action"] for v in history] == [v["action"] for v in late["windows"]]
    assert history[-1]["action"] == "correct"
    assert quiet["rules"]["watch"]["at"] is None
    assert late["rules"]["watch"]["at"] == 1510
    assert not late["rules"]["reactive"]["passed"] and late["rules"]["watch"]["passed"]


def test_rational_incompatibility_and_corrupt_witness():
    from fractions import Fraction

    outcomes = list(check())
    assert [t for t, _, _, k in outcomes if k == "excluded"] == [1240, 1330, 1420]
    j = json.loads((ROOT / "witness.json").read_text(), parse_float=Fraction)
    r = j["windows"][-2]
    r["weights"] = [[0, Fraction(0)]]
    with pytest.raises(ArithmeticError):
        verify(r, j["limits"])


def test_denominators_and_paired_scores():
    rows = load()
    assert len(rows) == 56
    assert summarize(rows) == json.loads((DATA / "summary.json").read_text())
    rows = load(ROOT)
    assert len(rows) == 63
    assert summary(rows) == json.loads((ROOT / "summary.json").read_text())
    assert [r["seed"] for r in rows[::3]] == [
        109000 + 3 * i + j for i in (0, 1, 2, 3, 4, 6, 7) for j in range(3)
    ]
    for row in rows:
        for rule in row["rules"].values():
            assert rule["passed"] == (
                row["prefix_ok"] and rule.get("peak", float("inf")) <= 0.005
            )
        ev = next((w for w in row["windows"] if w["action"] == "correct"), None)
        assert row["rules"]["watch"]["at"] == (ev and ev["clock"])
        assert abs(row["trace"][-1][0] - 0.0005 * row["start"] - 2.04) < 0.02


def test_last_clock_reuses_only_identical_decisions():
    records = [
        json.loads(line) for line in (ROOT / "last.jsonl").read_text().splitlines()
    ]
    for row, r in zip(load(ROOT), records, strict=True):
        assert (r["seed"], r["case"]) == (row["seed"], row["case"])
        if r["source"] == "new continuation":
            assert r["max_u_difference"] == r["max_q_difference"] == 0
            assert r["at"] == CLOCK[-1]
        else:
            assert r["peak"] == row["rules"][r["source"]]["peak"]
            if r["source"] == "nominal":
                assert row["windows"][-1]["change"] <= 0.005
            else:
                assert r["at"] == CLOCK[-1]
        assert r["passed"] == (row["prefix_ok"] and r["peak"] <= 0.005)
