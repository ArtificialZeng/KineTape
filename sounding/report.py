"""Do not pool identical mechanisms at different sensor placements."""

import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
MODES = ("active", "home", "instant", "random")


def rows():
    return json.loads((ROOT / "scores.json").read_text())


def outcome(r, mode):
    return r.get(mode, r.get("active", {}))


def why(r, mode):
    a = outcome(r, mode)
    if not a:
        return "gate_" + r["state"]
    if "placement" not in a:
        return "plan_" + a["status"]
    if not a["placement"]["ok"]:
        return "placement"
    if not a["turn"]["ok"]:
        return "terminal"
    return "pass" if a["success"] else "guard"


def stats(values):
    if not values:
        return None
    a = np.array(values)
    return {"min": float(a.min()), "median": float(np.median(a)), "max": float(a.max())}


def group(data):
    sets = defaultdict(list)
    for r in data:
        sets[r["seed"]].append(r)
    paired = data[0]["kind"] != "tree"
    assert all(
        [r["kind"] for r in d] == (["light", "heavy"] if paired else ["tree"])
        for d in sets.values()
    )

    def count(test):
        return sum(all(test(r) for r in d) for d in sets.values())

    def passed(d, m):
        return all(outcome(r, m).get("success", False) for r in d)

    result = {
        "draws": len(sets),
        "runs": len(data),
        "states_by_run": dict(Counter(r["state"] for r in data)),
        "queries_by_run": sum(r.get("active", {}).get("queries", 0) for r in data),
        "admit": count(lambda r: "active" in r),
        "event": count(lambda r: r["history"][-1]["event"] == r["event"]),
        "tree": count(lambda r: r.get("fit_parent") == r["parent"]),
        "site": count(lambda r: r.get("fit_site") == r["site"]),
        "all_correct": count(correct),
        "complete_and_correct": count(lambda r: correct(r) and r["active"]["success"]),
        "estimated_seconds": stats(
            [
                max(r["history"][-1]["seconds"] for r in d)
                for d in sets.values()
                if all("active" in r for r in d)
            ]
        ),
    }
    if data[0]["layout"] == "far":
        pairs = [d[1] for d in sets.values()]
        result["no_range_bound"] = stats([r["hypothetical_lower"] for r in pairs])
        result["unequal"] = sum(r["gap"]["obs"] is None for r in pairs)
        result["max_gap"] = {
            k: max(r["gap"][k] for r in pairs if r["gap"][k] is not None)
            for k in ["obs", "true", "acc"]
        }
        result["pose_gap"] = stats([r["pose_gap"] for r in pairs if "pose_gap" in r])
    for mode in MODES if data[0]["layout"] == "far" else ("active",):
        summary = {
            "success": sum(passed(d, mode) for d in sets.values()),
            "active_only": sum(
                passed(d, "active") and not passed(d, mode) for d in sets.values()
            ),
            "control_only": sum(
                passed(d, mode) and not passed(d, "active") for d in sets.values()
            ),
            "by_run": dict(Counter(why(r, mode) for r in data)),
        }
        for k in ["gain", "theta_error", "stroke_error", "mass_error", "seconds"]:
            summary[k] = stats(
                [
                    max(outcome(r, mode)[k] for r in d)
                    for d in sets.values()
                    if all(k in outcome(r, mode) for r in d)
                ]
            )
        summary["placement_error"] = stats(
            [
                max(outcome(r, mode)["placement"]["error"] for r in d)
                for d in sets.values()
                if all("placement" in outcome(r, mode) for r in d)
            ]
        )
        # Descriptive, post-study cost. Separate from the checkpoint error.
        summary["delivery_peak_by_run"] = stats(
            [
                outcome(r, mode)["placement"]["peak"]
                for r in data
                if "placement" in outcome(r, mode)
            ]
        )
        result[mode] = summary
    return result


def correct(r):
    return (
        r.get("fit_site") == r["site"]
        and r.get("fit_parent") == r["parent"]
        and r["history"][-1]["event"] == r["event"]
    )


def report():
    data = rows()
    groups = {
        f"{site}_{noise}": group(
            [r for r in data if r["layout"] == site and r["noise"] == noise]
        )
        for noise in [1, 10]
        for site in ["far", "side", "any"]
    }
    groups["far_both_noise_levels"] = group([r for r in data if r["layout"] == "far"])
    return groups


if __name__ == "__main__":
    print(json.dumps(report(), indent=2, allow_nan=False))
