"""Score the original, equal-horizon and final-gate outcomes separately."""

import json
from pathlib import Path
from statistics import mean, median

ROOT = Path(__file__).resolve().parent
METHODS = ("direct", "wave", "greedy")


def load():
    return [json.loads(f.read_text()) for f in sorted((ROOT / "data").glob("*.json"))]


def summary(x):
    return (
        {
            "n": len(x),
            "mean": mean(x),
            "median": median(x),
            "max": max(x),
            "min": min(x),
        }
        if x
        else {"n": 0}
    )


def group(rows):
    table = {}
    for key in METHODS:
        ds = [r.get(key, {}) for r in rows]
        counts = {
            k: sum(bool(d.get(k)) for d in ds)
            for k in ("graph", "mass_ok", "delivery", "ready", "forced", "policy")
        }
        metrics = {
            k: summary([d[k] for d in ds if k in d])
            for k in (
                "angular_error",
                "gain_error",
                "tip_path",
                "port_travel",
                "positive_work",
                "median_distance",
                "peak_distance",
                "last_distance",
                "closer",
                "first_delta",
                "pickup",
                "error",
            )
        }
        table[key] = {
            "scenes": len(rows),
            **counts,
            "gated_pass": sum(bool(d.get("ready") and d.get("forced")) for d in ds),
            "pickup_pass": sum(d.get("pickup", 1.0) <= 0.002 for d in ds),
            "time_s": summary([d["ticks"] / 2000 for d in ds if "ticks" in d]),
            "estimates": summary(
                [
                    abs(d["estimate"] - r["mass"])
                    for r, d in zip(rows, ds, strict=True)
                    if "estimate" in d
                ]
            ),
            "failed_if_forced": [
                r["seed"] for r, d in zip(rows, ds, strict=True) if not d.get("forced")
            ],
            **metrics,
        }
    pairs = [
        r
        for r in rows
        if all(k in r for k in METHODS) and len({r[k]["ticks"] for k in METHODS}) == 1
    ]
    table["matched_times"] = len(pairs)
    for k in ("tip_path", "positive_work", "port_travel", "median_distance"):
        ratios = [p["direct"][k] / p["wave"][k] for p in pairs]
        table[k + "_paired"] = {
            "direct_lower": sum(v < 1 for v in ratios),
            "ratio": summary(ratios),
        }
    return table


def report(rows):
    return {
        "all": group(rows),
        "vertical": group([r for r in rows if not r["oblique"]]),
        "oblique": group([r for r in rows if r["oblique"]]),
    }


if __name__ == "__main__":
    print(json.dumps(report(load()), indent=1))
