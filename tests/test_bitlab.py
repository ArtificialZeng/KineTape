import json
from pathlib import Path

import numpy as np
import pytest

from bitlab.check import lanes, replies, verify, verify_tree
from bitlab.controller import DATA, diagnose, guard, load
from bitlab.proof import verify as check_control


def test_observation_bounds():
    result = verify(DATA / "physical.npz")
    assert json.loads(json.dumps(result)) == json.loads(
        (DATA / "certificate.json").read_text()
    )
    assert [x["questions"] for x in result["adaptive"]] == [7, 10, 13, 16]
    assert result["fixed"]["minimum_fixed_queries"][-1] == 27


def test_action_bounds():
    r = check_control()
    assert r == json.loads((DATA / "proof.json").read_text())
    assert r["adaptive_lower"]["rejected_budget"] == 15 and r["adaptive_upper"] == 16
    assert r["with_contacts"] == [56, 0, 0]


def test_detect_bad_certificate():
    tree, queries = load(0)
    bits, _ = replies(lanes(), queries)
    tree[1] = 0
    with pytest.raises(ValueError):
        verify_tree((tree, queries), bits, 0)
    with pytest.raises(ValueError):
        diagnose(lambda *args: 7, load())
    with pytest.raises(ValueError):
        guard(-1)


def test_shift_cost():
    s = json.loads((DATA / "shift.json").read_text())
    a = np.asarray(s["answers"])
    assert a.shape == (24, 4, 65)
    assert (a == np.arange(65)).sum((0, 2)).tolist() == [950, 1363, 1516, 1494]


def test_workers():
    root = Path(__file__).resolve().parents[1] / "studies"
    stats = json.loads((root / "workers.json").read_text())
    assert len(set(r["study"] for r in stats)) == 10
    assert max(r["start_utc"] for r in stats) < min(r["finish_utc"] for r in stats)
    for row in stats:
        assert (row["model"], row["reasoning_effort"], row["exit"]) == (
            "gpt-6.3-astra",
            "xhigh",
            0,
        )
        assert json.loads((root / row["study"] / "result.json").read_text())


def test_one_snapshot():
    from bitlab.local_proof import report

    r = report()
    assert r == json.loads((DATA / "local-proof.json").read_text())
    assert (
        np.argmax(r["with_bit_separation_m"])
        == np.argmax(r["no_input_separation_m"])
        == 32
    )
    assert r["no_input_radius_sup_mm"] == pytest.approx(3.846982786)
    assert r["with_bit_radius_sup_mm"] == pytest.approx(19.647243703)
    assert r["early_stop"]["with_contacts"] == [56, 0, 0]
    assert sum(v["correct"] for v in r["summaries"].values()) == 7215
    fresh = [v for k, v in r["summaries"].items() if k.startswith("new_seed_")]
    assert sum(v["correct"] for v in fresh) == 2340
    assert sum(v["robust_19mm"] for v in fresh) == 2339
    assert r["gap_only_566_4_mm"]["new"] == dict(correct=2340, robust_19mm=2317)
    assert r["transfer"]["selector"]["correct"] == 2340
    assert r["transfer"]["largest_gap_difference_m"] < 1e-9
    assert 0.5315 < r["counterexample_gap_m"] < 0.5316


def test_command_information():
    from bitlab.controller import local_guard

    assert local_guard(0.5664, True) and not local_guard(0.5664, False)
    assert not local_guard(0.55, False)
    assert not local_guard(0.55 + 0.032, True)


def test_multiple_masks():
    from bitlab.multiple_check import report

    r = report()
    assert r == json.loads((DATA / "multiple-proof.json").read_text())
    assert r["lane_inputs"] == 2048 and r["masks"] == 2**64
    assert r["multi_floor_contacts"] == [14, 0, 0]
    assert r["distinct_commands"] == 34**8 and r["bits_to_index_commands"] == 41
    assert r["boundary_matches"] == 2**64
    assert r["masks_without_contact"] == [9**8, 2**64, 2**64]
    assert (r["mean_guards"], r["max_guards"]) == (14.0, 32)


def test_multiple_counterfactual_change():
    from bitlab.multiple_check import ROOT, summarize

    with np.load(DATA / "multiple.npz") as z:
        gap, hits, travel = (z[k] for k in ("gaps", "contacts", "travel"))
    with np.load(ROOT / "results/shared_speeds.npz") as z:
        fast = z["schedule"][7].reshape(8, 8)[:, 1:]
    # An adverse event in just one lane and one mask must exclude 256**7 assignments.
    hits[3, 111, 1] = 1
    assert (
        summarize(gap, fast, hits, travel)["masks_without_contact"][1] == 255 * 256**7
    )


def test_delay_counterexample():
    rows = json.loads((DATA / "delay.json").read_text())
    assert [x["lag_ms"] for x in rows] == list(range(480, 801, 40))
    assert all(
        x["first_contacts"][0] == [0, 1] and x["first_contacts"][2] is None
        for x in rows
    )
    assert [x["first_contacts"][1] for x in rows] == [None] * 4 + [[4, 5]] * 5
    assert [x["contacts"][1] > 0 for x in rows] == [False] * 4 + [True] * 5


def test_exception_replay():
    from bitlab.local_proof import worlds

    data = json.loads((DATA / "exception.json").read_text())
    assert data[0]["first_contacts"] == [[58, 59], [62, 63], None]
    assert data[0]["guarded_ids"] == [59]
    assert data[1]["bias"] == 0.54 and data[1]["first_contacts"][1] is None
    with np.load(DATA / "transfer-stop.npz") as z:
        c = worlds(z["contacts"]).sum(2)
        t = worlds(z["travel"]).sum(2)
    assert np.argwhere(c[:, :, 1]).tolist() == [[34, 59]]
    assert (c > 0).sum((0, 1)).tolist() == [2016, 1, 0]
    assert np.array_equal(c[34, 59], np.array(data[0]["trials"])[:, 0])
    assert np.allclose(t[34, 59], np.array(data[0]["trials"])[:, 1], rtol=0, atol=1e-9)
