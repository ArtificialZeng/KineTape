"""Independent algebra, liveness, channel and recording audits for prefix work."""

import json
from pathlib import Path

import numpy as np
import pytest

from prefix.score import decision, report
from prefix.work import Reference, bracket, crossings, gap

DATA = Path(__file__).resolve().parents[1] / "prefix"


def synthetic(scale, shift=0.0, gradient=True):
    t = np.r_[np.zeros(30), np.linspace(0, 1, 121), np.ones(30)]
    q = np.stack([t, shift * np.sin(4 * t) + shift], axis=1)
    tau = np.tile([scale, 0.0], (len(t), 1))
    if gradient:
        tau += q @ np.array([[2.0, 7.0], [7.0, 3.0]]) + [1.0, 6.0]
    return q, tau


def test_discrete_quadratic_background_drops_out_even_on_curved_mismatched_paths():
    axis = np.zeros(2), np.array([1.0, 0.0])

    def contrast(field, close):
        a, b = [
            list(crossings(axis, zip(*synthetic(m, s, field))))
            for m, s in ((0.2, -0.05), (0.5, 0.13))
        ]
        return gap(a[0], a[10], b[0], b[10], close)

    assert contrast(True, True) == pytest.approx(contrast(False, True), abs=1e-13)
    assert contrast(True, True) == pytest.approx(0.3 * 0.5)
    assert abs(contrast(True, False) - contrast(False, False)) > 0.2


def test_signed_joint_order_and_common_torque_bias_cancel_in_mass():
    def predictions(rotate):
        def path(m, x):
            q, tau = synthetic(m, x)
            if rotate:
                return q[:, ::-1] * [1, -1], tau[:, ::-1] * [1, -1] + [7, 8]
            return q, tau

        r = Reference(path(0.2, 0), path(0.6, 0))
        return np.array([h["mass"]["closed"] for h in r.predict(zip(*path(0.34, 0.1)))])

    assert predictions(True) == pytest.approx(np.full(17, 340.0))
    assert predictions(False) == pytest.approx(predictions(True))


def test_causal_generator_and_refusal_before_a_crossing():
    ref = Reference(synthetic(0.2), synthetic(0.6))
    trial = synthetic(0.5)
    rows = []

    def guarded():
        for i, pair in enumerate(zip(*trial)):
            rows.append(i)
            yield pair

    pred = ref.predict(guarded())
    for _ in range(10):
        h = next(pred)
        assert rows[-1] == h["row"]
    assert h["s"] == 0.55
    assert list(ref.predict(zip(trial[0][:3], trial[1][:3]))) == []


def test_strip_sign_and_irreversible_disagreement():
    assert bracket(-10, 10, -0.5, 0.5, -1, 0.1) == pytest.approx((0.4, 0.6))
    lo, hi = bracket(0.2, 0.3, 0.3, 0.2, 0, 0.1)
    assert lo > hi
    lo, hi = bracket(lo, hi, 0.25, -0.75, 1, 0.3)
    assert lo > hi


def test_archive_and_split_duplicate():
    hashes = json.loads((DATA / "sha256.json").read_text())
    assert len(hashes) == 35 and len(set(hashes.values())) == 34
    assert hashes["test/200_006.csv"] == hashes["train/200_007.csv"]
    rows = json.loads((DATA / "traces.json").read_text())
    assert len({hashes[r["key"]] for r in rows}) == 32
    assert all(
        hashes[k] not in {hashes[r["key"]] for r in rows}
        for k in ("train/200_001.csv", "train/600_001.csv")
    )
    assert report(rows) == json.loads((DATA / "scores.json").read_text())
    trial = next(r for r in rows if r["key"] == "test/300_001.csv")
    assert decision(trial, "0.08", "precision")["reason"] == "error"
    answer = decision(trial, "0.08", "threshold")
    assert answer["reason"] == "pass" and not answer["covers"]
