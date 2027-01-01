"""Pair-level comparisons. No dependency on the simulator."""

import json
from collections import Counter
from pathlib import Path
from statistics import median

from odometer.report import TWINS, both, sign

HERE = Path(__file__).resolve().parent
NAMES = (
    "active",
    "serial",
    "swapped",
    "frozen",
    "linear",
    "home",
    "single",
    "diagonal",
)


def describe(rows):
    worlds = [r[k] for r in rows for k in TWINS]
    done = [w for w in worlds if "knots" in w]
    bounded = [r for r in rows if r.get("tube_lower", 0) > 0.5]
    stats = {
        "pairs": len(rows),
        "events": sum(r["estimated"] == r["event"] for r in rows),
        "pull_alarms": sum(r["pull"] is not None for r in rows),
        "orders": sum(r.get("order") == r["path"] for r in rows),
        "max_prefix": max(r["prefix_max"] for r in rows),
        "median_distance_mm": median(r["distance"] for r in rows if "distance" in r),
        "mass_over_gain_abs_pct_median": median(
            100 * abs(r["fit_ratio"] / r["true_ratio"] - 1)
            for r in rows
            if "fit_ratio" in r
        ),
        "ideal": sum(r.get("ideal", {}).get("ok", False) for r in rows),
        "status": dict(Counter(w.get("status", "missing") for w in worlds)),
        "errors": dict(Counter(v["error"] for v in rows + worlds if "error" in v)),
        "failed_pairs": [r["seed"] for r in rows if not both(r, "active")],
        "wrong_worlds": [
            [r["seed"], k, r["ideal"]["ok"]]
            for r in rows
            for k in TWINS
            if r[k]["active"]["sent"] and not r[k]["active"]["pass"]
        ],
        "ticks_median": median(w.get("ticks", 0) for w in worlds),
        "serial_ticks_median": median(w.get("serial_ticks", 0) for w in worlds),
        "complete": len(done),
        "unanchored": sum(w["unanchored"] > 0 for w in done),
        "all_advance": sum(
            r[k].get("peak_active") == len(r["path"]) for r in rows for k in TWINS
        ),
        "min_sv": min(w["sv_min"] for w in done),
        "knots": sum(w["knots"] for w in done),
        "over_eps": sum(w["over"] for w in done),
        "ratio_max": max(w["ratio_max"] for w in done),
        "axis_budgets": sum(
            len(r["order"]) for r in rows for k in TWINS if "outside" in r[k]
        ),
        "outside": sum(w["outside"] for w in done),
        "tip_abs_median": median(abs(w["last"]) for w in done),
        "tip_abs_max": max(abs(w["last"]) for w in done),
        "worst_median": median(w["worst"] for w in done),
        "worst_max": max(w["worst"] for w in done),
    }
    if "tube_lower" in rows[0]:
        a = [r["tube_lower"] for r in rows]
        stats.update(
            tube_bound=[min(a), median(a), max(a)],
            excluded=len(bounded),
            excluded_pass=sum(both(r, "active") for r in bounded),
            inconclusive=[r["seed"] for r in rows if r not in bounded],
        )
    for name in NAMES:
        outcomes = [w[name] for w in worlds]
        sent = [v for v in outcomes if v["sent"]]
        stats[name] = {
            "both": sum(both(r, name) for r in rows),
            "individual": sum(v["pass"] for v in outcomes),
            "sent": len(sent),
            "wrong": sum(not v["pass"] for v in sent),
            "forced_physical": sum(v.get("physical", False) for v in outcomes),
            "mm_median": median(v["mm"] for v in sent) if sent else None,
            "deg_median": median(v["deg"] for v in sent) if sent else None,
        }
        if name in ("serial", "swapped"):
            stats[name]["vs_active"] = sign(rows, name)
    # Post hoc comparison. Force available endpoints or apply the finite model's gate to both.
    for method in ("active", "linear", "home", "single", "diagonal"):
        stats[method]["force_pairs"] = sum(
            all(r[k][method].get("physical", False) for k in TWINS) for r in rows
        )
        stats[method]["same_gate_pairs"] = sum(
            all(
                r[k]["active"]["sent"] and r[k][method].get("physical", False)
                for k in TWINS
            )
            for r in rows
        )
    stats["tip_1e3_effective_median"] = {
        m: median(
            1000 * abs(r[k]["last"])
            for r in rows
            for k in TWINS
            if "last" in r[k] and r[k]["active"]["sent"] == v
        )
        for m, v in (("sent", True), ("decline", False))
    }
    return stats


def report(rows):
    return {
        name: describe([r for r in rows if r["family"] == name])
        for name in ("terminal", "varied")
    }


if __name__ == "__main__":
    print(
        json.dumps(
            report(json.loads((HERE / "scores.json").read_text())),
            indent=2,
            allow_nan=False,
        )
    )
