"""Count whole encounters and paired controls without running the estimator."""

import json
from collections import Counter
from pathlib import Path
from statistics import median

from plumb.pairs import contrast


def distribution(values):
    x = sorted(values)
    return [x[0], median(x), x[-1]] if x else None


def paired(left, right, names):
    stats = contrast(list(zip(left, right, strict=True)), score)
    stats[names[0] + "_only"] = stats.pop("fast_only")
    stats[names[1] + "_only"] = stats.pop("mixed_only")
    return stats


def score(x):
    return bool(x and x["ok"])


def commands(records):
    items = [r for r in records if r]
    return {
        "available": len(items),
        "success": sum(map(score, items)),
        "median_mm": median(x["mm"] for x in items) if items else None,
        "median_deg": median(x["deg"] for x in items) if items else None,
    }


def report(rows):
    matched = [r.get("early_forced") for r in rows]
    all_free = [r.get("all_free", {}).get("result") for r in rows]
    extension = [r for r in rows if "fixed" in r]
    real = [r for r in rows if r["load"]["estimated"] is not None]
    early = [r for r in real if len(r["load"]["stages"]) == 1 and r["load"]["commit"]]
    identified = [r for r in rows if "identified" in r]
    correct = [r for r in identified if r["identified"]["support"]]
    g = [r["identified"]["geometry"] for r in identified]
    final = [r["final"] for r in rows]
    late = [r["final"] for r in extension]
    fixed = [r["fixed"]["result"] for r in extension]
    return {
        "pairs": len(rows),
        "pair_success": sum(r["pair_pass"] for r in rows),
        "strict_pair_success": sum(r["strict_pair"] for r in rows),
        "detected": len(real),
        "missed": len(rows) - len(real),
        "premature": sum(bool(r.get("premature")) for r in rows),
        "wrong_timestamps": {
            str(r["seed"]): r["load"]["estimated"] - r["event"]
            for r in real
            if r["load"]["estimated"] != r["event"]
        },
        "alarm_ms_min_med_max": distribution(
            r["load"]["alarm"] - r["event"] for r in real
        ),
        "pull_alarm": [r["seed"] for r in rows if r["pull"]["alarm"] is not None],
        "pull_commit": [r["seed"] for r in rows if r["pull"]["commit"]],
        "commits": sum(r["load"]["commit"] for r in rows),
        "deliveries": sum(r["delivered"] for r in rows),
        "false_commits": [
            r["seed"] for r in rows if r["load"]["commit"] and not r["delivered"]
        ],
        "early_commits": len(early),
        "early_deliveries": sum(r["delivered"] for r in early),
        "decisions": dict(
            Counter(
                r["load"]["stages"][-1]["reason"] if r["load"]["stages"] else "no_event"
                for r in rows
            )
        ),
        "final_forced": commands(final),
        "committed": commands([r["final"] for r in rows if r["load"]["commit"]]),
        "horizontal_mm_min_med_max": distribution(
            r["shear_mm"] for r in rows if "shear_mm" in r
        ),
        "vertical_mm_min_med_max": distribution(
            r["motion_mm"][2] for r in rows if "motion_mm" in r
        ),
        "tilt_deg_min_med_max": distribution(
            r["tilt_deg"] for r in rows if "tilt_deg" in r
        ),
        "nontrivial_targets": sum(
            r.get("tilt_deg", 0) > 0.5 and r.get("shear_mm", 0) > 1 for r in rows
        ),
        "models": len(identified),
        "support": len(correct),
        "exact_tree": sum(r["identified"]["exact"] for r in identified),
        "mass_error_pct": median(
            abs(r["identified"]["geometry"]["mass"] / r["mass"] - 1) * 100
            for r in identified
        ),
        "I_error_pct": median(x["relative_I"] * 100 for x in g),
        "kinds_correct": sum(
            r["identified"]["geometry"]["correct_kinds"] for r in correct
        ),
        "kinds_total": sum(r["axes"] for r in correct),
        "forecast_all_12": sum(x["all_12"] for x in g),
        "forecast_mm": median(v for x in g for v in x["point_mm"]),
        "forecast_deg": median(v for x in g for v in x["angle_deg"]),
        "both": sum(
            r["pair_pass"] and r["identified"]["geometry"]["all_12"] for r in identified
        ),
        "first": {
            "matched": commands(matched),
            "all_free": commands(all_free),
            "discordant": paired(all_free, matched, ("all_free", "matched")),
        },
        "extension": {
            "n": len(extension),
            "targeted": commands(late),
            "fixed": commands(fixed),
            "discordant": paired(fixed, late, ("fixed", "targeted")),
            "fixed_accepted": sum(
                r["fixed"]["stage"]["reason"] == "accept" for r in extension
            ),
            "fixed_delivered": sum(
                r["fixed"]["stage"]["reason"] == "accept"
                and score(r["fixed"]["result"])
                for r in extension
            ),
            "targeted_accepted": sum(r["load"]["commit"] for r in extension),
            "targeted_delivered": sum(r["delivered"] for r in extension),
        },
        "by_axes_commit_pair_strict_forecast": {
            str(n): [
                sum(r["load"]["commit"] for r in t),
                sum(r["pair_pass"] for r in t),
                sum(r["strict_pair"] for r in t),
                sum(
                    r.get("identified", {}).get("geometry", {}).get("all_12", False)
                    for r in t
                ),
            ]
            for n in range(6, 11)
            for t in [[x for x in rows if x["axes"] == n]]
        },
    }


if __name__ == "__main__":
    data = json.loads(Path(__file__).with_name("scores.json").read_text())
    print(json.dumps(report(data), indent=2, allow_nan=False))
