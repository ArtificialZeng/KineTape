"""Read-only outcome summaries. Unit of analysis is a pair of goals."""

import json
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).parent


def group(rows):
    out = {"bodies": len(rows)}
    for name in ("near", "far"):
        tasks = [r["tasks"][name] for r in rows]
        final = [t["final"] for t in tasks]
        passed = [f for f in final if f["checked"] and f["delivery"]]
        entry = {
            "stages": dict(Counter(len(t["stages"]) for t in tasks)),
            "median_samples": float(
                np.median([t["stages"][-1]["samples"] for t in tasks])
            ),
            "decisions": dict(Counter(f["reason"] for f in final)),
            "verified_delivery": len(passed),
            "strict": sum(f["strict"] for f in final),
            "direct": sum(f["direct"] for f in passed),
            "multi_direct": sum(f["direct"] and len(f["orders"]) > 1 for f in passed),
            "remaining": dict(Counter(len(f["orders"]) for f in passed)),
            "read_counts": dict(Counter(len(f.get("queries", [])) for f in final)),
            "point_delivery": sum(t["point"]["delivery"] for t in tasks),
            "point_accepted": sum(t["point"]["reason"] == "go" for t in tasks),
            "early": sum(
                t["early"]["checked"] and t["early"]["delivery"] for t in tasks
            ),
            "lost_true_order": [
                r["seed"]
                for r, f in zip(rows, final, strict=True)
                if "truth_kept" in f and not f["truth_kept"]
            ],
            "overruns": [
                r["seed"]
                for r, f in zip(rows, final, strict=True)
                if f["checked"] and (not f["inside"] or not f["delivery"])
            ],
            "failures": [
                r["seed"]
                for r, f in zip(rows, final, strict=True)
                if not (f["checked"] and f["delivery"])
            ],
        }
        for key in ["actual", "cover", "progress", "tracking", "twist_error"]:
            items = [f[key] for f in passed if key in f]
            if items:
                entry[key + "_min_median_max"] = np.percentile(
                    items, [0, 50, 100], axis=0
                ).tolist()
        out[name] = entry
    pairs = [(r["tasks"]["near"], r["tasks"]["far"]) for r in rows]
    out["stage_difference_far_minus_near"] = dict(
        Counter(len(b["stages"]) - len(a["stages"]) for a, b in pairs)
    )
    out["direct_near_probe_far"] = sum(
        a["final"]["checked"]
        and b["final"]["checked"]
        and a["final"]["direct"]
        and not b["final"]["direct"]
        for a, b in pairs
    )
    return out


def report():
    data = json.loads((ROOT / "scores.json").read_text())
    assert [r["seed"] for r in data] == list(range(132000, 132084))
    follow = json.loads((ROOT / "calibrated.json").read_text())
    assert [r["seed"] for r in follow] == list(range(133000, 133048))
    paired = group(follow)
    paired["underestimates"] = [r["seed"] for r in follow if r["cap"] < r["noise"]]
    paired["ratio_min_median_max"] = np.percentile(
        [r["cap"] / r["noise"] for r in follow], [0, 50, 100]
    ).tolist()
    for name in ["near", "far"]:
        paired[name]["wide"] = dict(Counter(r["wide"][name] for r in follow))
    return {
        "full_cap": group(data[:72]),
        "loose_cap": group(data[72:]),
        "calibrated": paired,
    }


if __name__ == "__main__":
    print(json.dumps(report(), indent=1))
