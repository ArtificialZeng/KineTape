"""Recompute summaries from the recorded scores and the coupling audit."""

import json
from collections import Counter
from math import comb, degrees
from pathlib import Path
from statistics import median

ROOT = Path(__file__).parent


def read(name):
    return json.loads((ROOT / (name + ".json")).read_text())


def middle(x):
    return median(x) if x else None


def contrast(a, b):
    wins = sum(x < y for x, y in zip(a, b, strict=True))
    losses = sum(x > y for x, y in zip(a, b, strict=True))
    n = wins + losses
    p = min(1.0, 2 * sum(comb(n, k) for k in range(min(wins, losses) + 1)) / 2**n)
    return {
        "median_first": middle(a),
        "median_second": middle(b),
        "lower": wins,
        "higher": losses,
        "ties": len(a) - n,
        "sign_test": p,
    }


def ratio(result):
    return max(result["mm"], result["deg"] / 0.5)


def carry(rows, audit):
    assert (
        [r["seed"] for r in rows]
        == [r["seed"] for r in audit]
        == list(range(369700, 369720))
    )
    valid = [r for r in rows if "outcome" in r]
    truth = [r for r in audit if "chosen" in r]
    assert [r["seed"] for r in valid] == [r["seed"] for r in truth]
    out = {
        "total": len(rows),
        "available": len(valid),
        "passed": sum(r["passed"] for r in rows),
        "misses": [r["seed"] for r in rows if r["estimated"] is None],
        "incorrect_times": [r["seed"] for r in rows if r["estimated"] != r["event"]],
        "pull_alarms": [r["seed"] for r in rows if r["pull"] is not None],
        "support": sum(r["support"] for r in valid),
        "exact_tree": sum(r["exact_tree"] for r in valid),
        "exact_order": sum(r["exact_order"] for r in valid),
        "early": sum(r["stop"] == "home" for r in valid),
        "visits": sum(r["stop"] == "chosen" for r in valid),
        "after_visit_passed": sum(r["passed"] and r["stop"] == "chosen" for r in valid),
        "false_commits": [
            r["seed"] for r in valid if r["commit"] and not r["outcome"]["ok"]
        ],
        "declined": [r["seed"] for r in rows if not r["commit"]],
        "declined_would_pass": [
            r["seed"] for r in valid if not r["commit"] and r["outcome"]["ok"]
        ],
        "missing": [r["seed"] for r in rows if "outcome" not in r],
        "same_choice": sum(r["chosen"]["index"] == 0 for r in valid),
    }
    for name in ["initial", "home", "chosen", "fixed"]:
        data = [
            r[name] if name in ("initial", "home") else r[name]["result"] for r in valid
        ]
        out[name] = {
            "forced_ok": sum(h["ok"] for h in data),
            "median_mm": middle([h["mm"] for h in data]),
            "median_deg": middle([h["deg"] for h in data]),
            "median_normalized": middle([ratio(h) for h in data]),
        }
        if name in ("chosen", "fixed"):
            a = [r[name] for r in valid]
            b = [r[name] for r in truth]
            out[name].update(
                accepted=sum(h["commit"] for h in a),
                false_commits=sum(h["commit"] and not h["result"]["ok"] for h in a),
                progress=middle([h["progress"] for h in a]),
                positive=sum(h["progress"] > 0 for h in a),
                vs_tangent=contrast(
                    [h["forecast"] for h in a], [h["tangent"] for h in a]
                ),
                vs_tangent_true=contrast(
                    [h["physical"] for h in b], [h["linear"] for h in b]
                ),
                reference_noise=middle([h["measurement"] for h in b]),
            )
    out["chosen_vs_fixed"] = contrast(
        *[[ratio(r[a]["result"]) for r in valid] for a in ["chosen", "fixed"]]
    )
    out["chosen_only"] = [
        r["seed"]
        for r in valid
        if r["chosen"]["result"]["ok"] and not r["fixed"]["result"]["ok"]
    ]
    out["fixed_only"] = [
        r["seed"]
        for r in valid
        if not r["chosen"]["result"]["ok"] and r["fixed"]["result"]["ok"]
    ]
    return out


def turn(rows):
    assert [r["seed"] for r in rows] == list(range(391800, 391900))
    table = []
    for index in range(3):
        a = [r["cases"][index] for r in rows]
        b = [x for x in a if x["reason"] == "commit"]
        commands = [
            (r["cases"][index], r["goal_deg"])
            for r in rows
            if r["cases"][index]["reason"] == "commit"
        ]
        e = [x["error_deg"] for x in b]
        inputs = [len(x["track"]) for x in b]
        table.append(
            {
                "eps": a[0]["eps"],
                "count": len(a),
                "decisions": Counter(x["reason"] for x in a),
                "successful": sum(x["success"] for x in a),
                "false_commits": sum(not x["success"] for x in b),
                "bound_violations": sum(
                    x["error_deg"] > degrees(x["bound"]) + 1.0e-8 for x in b
                ),
                "support_errors": sum(x.get("support") is False for x in a),
                "rate_excluded": sum(x.get("contains") is False for x in a),
                "slides": sum(x.get("kind") == 1 for x in a),
                "nominal": sum(x.get("nominal_deg", 180) <= 0.5 for x in a),
                "max_error": max(e, default=None),
                "median_error": middle(e),
                "samples_min_med_max": [
                    min(inputs, default=None),
                    middle(inputs),
                    max(inputs, default=None),
                ],
                "samples_all": middle([len(x["track"]) for x in a]),
                "progress_at_decision": middle(
                    [
                        degrees(x["track"][-1][0] * x["rate"]) / goal
                        for x, goal in commands
                    ]
                ),
                "committed_by_kind": Counter(str(x["kind"]) for x in b),
            }
        )
    return table


def uneven(rows):
    assert [r["seed"] for r in rows] == list(range(405000, 405040))
    out = {
        "total": len(rows),
        "slides": sum(r.get("kind") == 1 for r in rows),
        "wrong_support": sum(r.get("carrier") is False for r in rows),
    }
    for name in ("adjusted", "constant"):
        stream = [r[name] for r in rows]
        b = [x for x in stream if x["reason"] == "commit"]
        e = [degrees(x["error"]) for x in b]
        samples = [len(x["track"]) for x in b]
        out[name] = {
            "decisions": Counter(x["reason"] for x in stream),
            "successful": sum(x.get("success", False) for x in stream),
            "bound_violations": sum(x["error"] > x["bound"] + 1.0e-9 for x in b),
            "false_commits": sum(not x["success"] for x in b),
            "excluded": sum(
                any(
                    len(t) < (6 if name == "adjusted" else 4)
                    or t[-2] is None
                    or not t[-2] - 1.0e-9 <= r["rate"] <= t[-1] + 1.0e-9
                    for t in r[name]["track"]
                )
                for r in rows
            ),
            "max_error": max(e, default=None),
            "median_error": middle(e),
            "samples_min_med_max": [
                min(samples, default=None),
                middle(samples),
                max(samples, default=None),
            ],
            "median_samples": middle([len(x["track"]) for x in stream]),
        }
    return out


if __name__ == "__main__":
    print(
        json.dumps(
            {
                "transfer": carry(read("scores"), read("audit")),
                "turn": turn(read("strokes")),
                "uneven": uneven(read("uneven")),
            },
            indent=2,
            allow_nan=False,
        )
    )
