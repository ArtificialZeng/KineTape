"""Score each seed once. A matched seed requires both mechanisms to pass."""

import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

MODES = ("lift", "blend", "servo", "lag")
ROOT = Path(__file__).resolve().parent


def rows():
    return json.loads((ROOT / "scores.json").read_text())


def summary(records):
    draws = defaultdict(list)
    for r in records:
        draws[r["seed"]].append(r)
    pairs = records[0]["kind"] != "tree"
    assert all(
        [r["kind"] for r in d] == (["light", "heavy"] if pairs else ["tree"])
        for d in draws.values()
    )
    decisions = Counter()
    for d in draws.values():
        assert len({(r["state"], r["history"][-1]["seconds"]) for r in d}) == 1
        decisions[d[0]["state"]] += 1
    accepted = [d for d in draws.values() if d[0]["state"] == "go"]

    def count(test, cohort=accepted):
        return sum(all(test(r) for r in d) for d in cohort)

    result = {
        "draws": len(draws),
        "bodies": len(records),
        "decisions": dict(decisions),
        "exact_event_on_go": count(lambda r: r["event"] == r["history"][-1]["index"]),
        "exact_event_last_prefix": count(
            lambda r: r["event"] == r["history"][-1]["index"], draws.values()
        ),
        "stop_seconds": dict(Counter(d[0]["history"][-1]["seconds"] for d in accepted)),
        "max_b_error": max(r["max_b_error"] for d in accepted for r in d),
        "placed": count(lambda r: r["placement"]["ok"]),
    }
    if pairs:
        gaps = [d[1]["pair_error"] for d in draws.values()]
        result["pair_gap"] = {}
        for k in gaps[0]:
            vals = [x[k] for x in gaps if x[k] is not None]
            result["pair_gap"][k] = {
                "unequal": len(gaps) - len(vals),
                "below": sum(x < 1.0e-7 for x in vals),
                "maximum": max(vals, default=None),
            }
    for m in MODES:

        def passes(d, mode):
            return all(r[mode]["success"] for r in d)

        peaks = [max(r[m]["peak"] for r in d) for d in accepted]
        result[m] = {
            "complete": count(lambda r, m=m: r[m]["success"]),
            "terminal": count(lambda r, m=m: r[m]["ok"]),
            "within_guard": sum(p <= 0.01 for p in peaks),
            "median_peak": float(np.median(peaks)),
            "max_peak": max(peaks),
            "reads_first_member": sum(d[0][m]["reads"] for d in accepted),
            "lift_only": sum(passes(d, "lift") and not passes(d, m) for d in accepted),
            "other_only": sum(passes(d, m) and not passes(d, "lift") for d in accepted),
        }
    return result


def report():
    records = rows()
    return {
        name: summary([r for r in records if r["seed"] // 1000 == 2181 + i])
        for i, name in enumerate(("paired", "trees", "paired_10x", "trees_10x"))
    }


if __name__ == "__main__":
    print(json.dumps(report(), indent=2, allow_nan=False))
