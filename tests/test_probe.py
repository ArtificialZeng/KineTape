"""Frozen certificates use the NumPy dependency only."""

import hashlib
import json
from itertools import product
from pathlib import Path

import numpy as np
import pytest

from benchmarks.check_probes import verify
from benchmarks.check_transfer import check as transfer
from benchmarks.probe_local import check as local
from kinetape.probe import decode, design

DATA = Path(__file__).resolve().parents[1] / "results"


@pytest.mark.parametrize("name,d,n", [("shared", 7, 65), ("probe", 4, 28)])
def test_frozen(name, d, n):
    check = verify(name)
    report = json.loads((DATA / "probe_report.json").read_text())[name]
    assert all(report[k] == v for k, v in check.items())
    b = (DATA / f"{name}_book.json").read_bytes()
    native = json.loads((DATA / f"{name}_native.json").read_text())
    assert hashlib.sha256(b).hexdigest() == native["source_sha256"]
    assert native["cases"] == native["correct_unique_diagnoses"] == n
    assert native["inter_cart_contact_rows"] == native["slots_different_vs_book"] == 0
    assert native["contact_positive_control_rows"] > 0
    obj = json.loads(b)
    counts = np.asarray(obj["counts"])
    labels = obj["hypotheses"]
    assert len({tuple(v["faults"]) for v in native["rows"]}) == n
    for row in native["rows"]:
        assert (
            row["single_world_counts"]
            == row["separate_world_counts"]
            == obj["counts"][labels.index(row["faults"])]
        )
    errors = (d - 1) // 2
    for i, word in enumerate(counts):
        r = word.tolist()
        r[:errors] = [64] * errors
        r[errors : d - errors - 1] = [None] * (d - 1 - 2 * errors)
        assert decode(counts, r, d) == i
    assert decode(counts, [None] * 24, d) is None


def test_unseen():
    assert transfer() == json.loads((DATA / "transfer_report.json").read_text())
    assert local().shape == (24, 8)


def test_rejection_and_erasure():
    table = [[1, 2, 1, 3], [2, 1, 3, 2]]
    assert decode(table, [1, 2, None, 2], 4) == 0
    assert decode(table, [1, 2, 3, 2], 4) is None
    with pytest.raises(ValueError):
        decode(table, [1, 2], 4)
    with pytest.raises(ValueError):
        decode(table, [1, 2, 3, 4], 5)


def test_search_matches_brute_force():
    pytest.importorskip("scipy")
    g = np.repeat(np.arange(4), 3)
    rng = np.random.default_rng(16)
    c = rng.integers(0, 4, size=(8, 12))

    def score(idx):
        mat = c[:, list(idx)]
        ii, jj = np.triu_indices(len(mat), 1)
        return (mat[ii] != mat[jj]).sum(axis=1).min()

    best = max(score(idx) for idx in product(*np.arange(12).reshape(4, 3)))
    result = design(c, g, np.ones(len(g)), batch=3)
    assert result.distance == score(result.columns) == best
    assert np.array_equal(g[list(result.columns)], range(4))
    with pytest.raises(ValueError):
        design(c, g + 1, np.ones(len(g)))
