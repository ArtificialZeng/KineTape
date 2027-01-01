"""Report source and partner outcomes with exact intervals by seed."""

import json
from collections import Counter
from pathlib import Path

from scipy.stats import binomtest

from prism.report import groups, stats

BASE = Path(__file__).parent


def rows():
    return json.loads((BASE / "scores.json").read_text())


def lower(r):
    a, b = [v["theta"] for v in r["worlds"]]
    x, y = [(1 - t) / t if r["layout"] == "far" else 1 - t for t in (a, b)]
    return 20 * abs(x - y) / (x + y)


def scores(data, key):
    u = groups(data)

    def wins(r):
        return all(m[key]["success"] for m in r["worlds"])

    n = sum(all(wins(r) for r in unit) for unit in u)
    logs = [m[key] for r in data for m in r["worlds"]]

    def mm(k):
        return stats([s[k] for s in logs if k in s], 1000)

    return {
        "draws": len(u),
        "complete": n,
        "ci": list(binomtest(n, len(u)).proportion_ci()),
        "pairs": sum(map(wins, data)),
        "pair_draws": len(data),
        "source": sum(r["worlds"][r["source"]][key]["success"] for r in data),
        "partner": sum(r["worlds"][1 - r["source"]][key]["success"] for r in data),
        "runs": len(logs),
        "outcomes": Counter(
            m[key].get("reason", r["policy"].get("reason", "no route"))
            for r in data
            for m in r["worlds"]
        ),
        "end_mm": mm("final"),
        "placement_mm": mm("placement"),
        "tube_mm": mm("tube"),
        "peak_mm": mm("peak_drift"),
    }


def report(data):
    out = {}
    for noise, key in [(1, "regular"), (10, "stress")]:
        d = [r for r in data if r["noise"] == noise]
        e = [v for r in d for m in r["worlds"] for v in m["events"]]
        x = out[key] = {k: scores(d, k) for k in ["active", "off"]}
        x.update(
            gap=stats([r["gap"] for r in d]),
            drift=stats([v[1] for v in e]),
            spin=stats([v[2] for v in e]),
            mass_ratio_error=stats(
                [
                    abs(r["ratio_ref"] - r["policy"]["ratio"])
                    for r in d
                    if "ratio" in r["policy"]
                ]
            ),
            decisions=sum("switch" in r["policy"] for r in d),
            tree_site=sum(
                r["policy"].get("parent") == r["parent_ref"]
                and r["policy"]["site"] == r["site_ref"]
                for r in d
            ),
            frame=sum(r["policy"].get("event") == r["event_ref"] for r in d),
        )
        for layout in ["near", "far"]:
            unit = [r for r in d if r["layout"] == layout]
            x[layout] = {
                "seconds": stats([r["seconds"] for r in unit]),
                "assists": Counter(
                    str(len(r["worlds"][0]["events"]) // 2) for r in unit
                ),
                "min_lower_mm": min(map(lower, unit)),
                "all_pass": sum(
                    all(m["active"]["success"] for m in r["worlds"]) for r in unit
                ),
            }
    return out


if __name__ == "__main__":
    print(json.dumps(report(rows()), indent=2, allow_nan=False))
