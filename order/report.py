"""Aggregate the published per-trial records, without replaying the physics."""

import json
from collections import Counter
from math import comb
from pathlib import Path
from statistics import median

ROOT = Path(__file__).parent
METHODS = ["tree", "threshold", "dp", "peel", "order"]


def paired(a, b):
    gain = sum(y and not x for x, y in zip(a, b, strict=True))
    loss = sum(x and not y for x, y in zip(a, b, strict=True))
    n = gain + loss
    p = min(1.0, 2 * sum(comb(n, i) for i in range(min(gain, loss) + 1)) / (2**n))
    return {"gain": gain, "loss": loss, "two_sided_p": p}


def accuracy(rows):
    return {name: sum(r.get(name) == r["path"] for r in rows) for name in METHODS}


def policy(rows):
    return {
        "pass": sum(r["pass"] for r in rows),
        "false_commit": sum(r["commit"] and not r["forced"]["ok"] for r in rows),
        "decline": sum(not r["commit"] for r in rows),
        "forced_success": sum(r.get("forced", {}).get("ok", False) for r in rows),
        "stops": dict(Counter(r["stop"] for r in rows)),
        "after_visit_pass": sum(r["pass"] and r["stop"] == "measure" for r in rows),
        "errors": dict(Counter(r["error"] for r in rows if "error" in r)),
        "failed_seeds": [r["seed"] for r in rows if not r["pass"]],
    }


def report(rows, archive, stress, audit):
    assert (
        [r["seed"] for r in rows]
        == [r["seed"] for r in stress]
        == [r["seed"] for r in audit]
    )
    assert len({r["seed"] for r in rows}) == len(rows)
    truths = {(r["seed"], str(j)) for r in rows for j in r["ratios"]}
    pred = {(r["seed"], str(j)) for r in rows for j in r.get("slides", [])}
    errors = [
        abs(w / r["ratios"][j] - 1)
        for r in rows
        for j, w in r.get("weights", {}).items()
        if j in r["ratios"]
    ]
    counts = {
        k: policy([dict(r[k], seed=r["seed"]) for r in rows]) for k in ["old", "new"]
    }
    counts["paired"] = paired(*[[r[k]["pass"] for r in rows] for k in ["old", "new"]])
    order = {k: [r.get(k) == r["path"] for r in rows] for k in METHODS}
    gaps = [r for r in rows if r.get("bounds", [0, 0])[1] > r.get("bounds", [0, 0])[0]]
    choices = [r for r in stress if r["stop"] in {"reroute", "direct"}]
    return {
        "archive": accuracy(archive),
        "n": len(rows),
        "detected": sum(r["estimated"] is not None for r in rows),
        "exact_time": sum(r["estimated"] == r["event"] for r in rows),
        "pull_alarms": sum(r["pull"] is not None for r in rows),
        "support": sum(set(r.get("order", [])) == set(r["path"]) for r in rows),
        "order": accuracy(rows),
        "order_paired": {k: paired(order[k], order["order"]) for k in METHODS[:-1]},
        "unique_optima": len(gaps),
        "unique_wrong": sum(r["peel"] != r["path"] for r in gaps),
        "slides": {
            "true": len(truths),
            "found": len(truths & pred),
            "extra": len(pred - truths),
            "measured": len(errors),
            "false_measurements": sum(len(r.get("weights", {})) for r in rows)
            - len(errors),
            "median_relative": median(errors) if errors else None,
            "worst_relative": max(errors, default=None),
        },
        "transfer": counts,
        "stress": {
            "stops": dict(Counter(r["stop"] for r in stress)),
            "max_orders_searched": max(
                (
                    r["orders"]
                    for r in stress
                    if "orders" in r and r["stop"] != "overflow"
                ),
                default=None,
            ),
            "baseline_pass": sum(r["pass"] for r in choices if r["stop"] == "direct"),
            "pass": sum(r["pass"] for r in choices),
            "false_commit": [r["seed"] for r in choices if not r["result"]["ok"]],
            "rerouted": [r["seed"] for r in choices if r["stop"] == "reroute"],
            "shared": sum(r["source"] == "shared" for r in choices),
            "truth_outside": [
                d["seed"]
                for r, d in zip(stress, audit, strict=True)
                if d["available"] and (d["true"] is None or d["true"] > r["eps"])
            ],
        },
    }


def read(name):
    return json.loads((ROOT / f"{name}.json").read_text())


if __name__ == "__main__":
    print(
        json.dumps(
            report(*[read(n) for n in ("scores", "archive", "robust", "audit")]),
            indent=2,
        )
    )
