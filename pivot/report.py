"""Calculate endpoints solely from archived rows. No engine or controller."""

import json
from pathlib import Path
from statistics import median

from scipy.stats import binomtest


def read(name):
    return json.loads(Path(f"pivot/{name}.json").read_text())


def interval(hit, n):
    return list(binomtest(hit, n).proportion_ci())


def med(rows, key):
    values = [r[key] for r in rows if key in r]
    return {"n": len(values), "median": median(values) if values else None}


def count(rows, key):
    return sum(x.get(key, False) for x in rows)


def dynamics(rows):
    result = {
        "pairs": len(rows),
        "minimum_second_moment": min(r["min_second_moment"] for r in rows),
    }
    for field in ["empty", "loaded", "pivot"]:
        result[field] = {
            k: [min(r[field][k] for r in rows), max(r[field][k] for r in rows)]
            for k in ["relative_metric", "max_pose"]
        }
    result["max_scale_error_m"] = max(r["scale_error"] for r in rows)
    for field in ["separation", "bound_mm", "ratio"]:
        result[field] = [
            min(r[field] for r in rows),
            median(r[field] for r in rows),
            max(r[field] for r in rows),
        ]
    return result


def paired(rows):
    hit = count(rows, "hit")
    members = [x for r in rows for x in r["members"]]

    def swapped(r):
        a, b = r["members"]
        return all(
            "fit" in i
            and i["measured_path"] == j["path"]
            and abs(i["fit"] - j["theta"]) <= 0.01
            for i, j in [(a, b), (b, a)]
        )

    return {
        "pairs": len(rows),
        "hit": hit,
        "ci": interval(hit, len(rows)),
        "swapped": sum(map(swapped, rows)),
        "member_hits": count(members, "correct"),
        "both_fitted": sum("fit" in r["members"][0] for r in rows),
        "abs_error": med(members, "abs_error"),
        "line_mm": med(members, "mean_line_mm"),
    }


def group(rows):
    n = len(rows)
    hit = count(rows, "hit")
    states = {
        s: sum(r["state"] == s for r in rows)
        for s in ("empty", "rank", "withhold", "budget", "stop")
    }
    assert sum(states.values()) == n
    both = free = tied = 0
    for r in rows:
        if "prefix" not in r:
            continue
        a, b = (r["prefix"][k]["correct"] for k in ("both", "free"))
        both += a
        free += b
        tied += a and b
    discord = both + free - 2 * tied
    prefix = {
        "both": both,
        "free": free,
        "both_only": both - tied,
        "free_only": free - tied,
        "p": binomtest(both - tied, discord).pvalue if discord else 1.0,
    }
    for k in ("both", "free"):
        prefix[k + "_mm"] = med(
            [r["prefix"][k] for r in rows if "prefix" in r], "mean_line_mm"
        )
    guarded = sum(r.get("guarded", False) and r["hit"] for r in rows)
    return {
        "n": n,
        "hit": hit,
        "ci": interval(hit, n),
        "states": states,
        "tree": count(rows, "tree"),
        "correct": count(rows, "correct"),
        "joint": sum(r["hit"] and r["correct"] and r["tree"] for r in rows),
        "false": states["stop"] - hit,
        "guarded_hit": guarded,
        "guarded_false": count(rows, "guarded") - guarded,
        "prefix": prefix,
        "medians": {
            key: med(rows, key)
            for key in [
                "mean_line_mm",
                "max_line_mm",
                "max_deg",
                "pivot_mm",
                "abs_error",
                "arm_mm",
                "error_mm",
                "ticks",
                "route_mm",
                "peak_mm",
                "drift",
                "speed",
            ]
        },
    }


def report():
    scores = read("scores")
    return {
        "dynamics": dynamics(read("twins")),
        "paired": paired(read("pairs")),
        **{
            name: group([r for r in scores if r["group"] == name])
            for name in ["tip", "tree", "noise"]
        },
    }


if __name__ == "__main__":
    print(json.dumps(report(), allow_nan=False, indent=2))
