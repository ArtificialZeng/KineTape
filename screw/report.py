"""Aggregate the frozen ledger without simulating any case again."""

import json
from collections import Counter
from pathlib import Path

import numpy as np


def summary(group):
    def count(k):
        return sum(bool(x.get(k)) for x in group)

    detail = [x for x in group if "model" in x]
    probes = [x for x in group if "progress" in x]
    out = {
        "n": len(group),
        "decisions": dict(Counter(x["reason"] for x in group)),
        "stop_samples": dict(Counter(x["log"][-1][0] for x in group if x["log"])),
        "passed": {
            k: count(k)
            for k in (
                "strict",
                "delivery",
                "all_types",
                "path",
                "ordered",
                "best_ordered",
                "direct",
            )
        },
        "strict_failures": [x["seed"] for x in group if not x["strict"]],
        "kinematic": {
            k: sum(x["modes"].get(k, {}).get("ok", False) for x in group)
            for k in ("measured", "best_fit", "labels", "linear", "slopes")
        },
        "pairs_both_main_direct_neither": [
            sum(
                (int(bool(x.get("delivery"))) * 2 + int(bool(x.get("direct")))) == i
                for x in group
            )
            for i in (3, 2, 1, 0)
        ],
        "queries": len(probes),
        "positive_progress": sum(x["progress"] > 0 for x in probes),
        "retained": dict(Counter(x["kept"] for x in group if "kept" in x)),
        "type_counts": {
            k: [
                sum(
                    a == k and b == k
                    for x in detail
                    for a, b in zip(x["kind"], x["model"]["kind"])
                ),
                sum(a == k for x in detail for a in x["kind"]),
            ]
            for k in (1, 2, 3)
        },
        "twist_passes": [
            sum(x[k] <= 0.03 for x in detail) for k in ("twist_error", "gravity_error")
        ],
    }
    for key in (
        "twist_error",
        "gravity_error",
        "lever_mm",
        "mass_error",
        "hold",
        "direct_error",
        "peak",
        "progress",
        "gap",
        "default_gap",
    ):
        data = [
            x[key]
            for x in group
            if key in x and (key != "gap" or x.get("classes", 0) > 1)
        ]
        if data:
            out[key + "_median_max"] = np.percentile(data, [50, 100], axis=0).tolist()
    return out


if __name__ == "__main__":
    rows = json.loads(Path(__file__).with_name("scores.json").read_text())
    assert [v["seed"] for v in rows] == [*range(129000, 129132), *range(129200, 129240)]
    print(
        json.dumps(
            {
                k: summary(g)
                for k, g in zip(
                    ["nominal", "translation", "stress"],
                    [rows[:120], rows[120:132], rows[132:]],
                    strict=True,
                )
            },
            indent=1,
        )
    )
