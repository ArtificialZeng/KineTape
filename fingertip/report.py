"""Score saved paired outcomes. Diagnostic forced launches stay separate."""

import json
import statistics as st
from pathlib import Path

ROOT = Path(__file__).resolve().parent
METHODS = ("short", "active", "matched")


def load():
    return [json.loads(f.read_text()) for f in sorted((ROOT / "data").glob("*.json"))]


def success(r, key, force=False):
    d = r.get(key, {})
    return bool(
        d.get("passed")
        and abs(d["estimate"] - r["mass"]) <= 0.05 * r["mass"]
        and (force or not d.get("abstain"))
    )


def stats(values):
    return (
        {
            "n": len(values),
            "median": st.median(values),
            "mean": st.mean(values),
            "max": max(values),
        }
        if values
        else {"n": 0}
    )


def summary(rows):
    out = {}
    for k in METHODS:
        branches = [r.get(k, {}) for r in rows]

        def values(field, branches=branches):
            return [d[field] for d in branches if field in d]

        rel = [
            abs(r[k]["estimate"] - r["mass"]) / r["mass"]
            for r in rows
            if "estimate" in r.get(k, {})
        ]
        final = [d["attempts"][-1] for d in branches if d.get("attempts")]
        out[k] = {
            "total": len(rows),
            "correct_order": sum(d.get("graph", False) for d in branches),
            "best_visual_order": sum(
                r[k]["attempts"][-1]["visual"] == r["truth"] for r in rows if k in r
            ),
            "pickup_pass": sum(v <= 0.002 for v in values("pickup")),
            "mass_pass": sum(m <= 0.05 for m in rel),
            "delivery_pass_if_forced": sum(d.get("delivery", False) for d in branches),
            "pass": sum(success(r, k) for r in rows),
            "pass_if_forced": sum(success(r, k, True) for r in rows),
            "refused": sum(bool(d.get("abstain")) for d in branches),
            "final_gate": sum(d.get("ready", False) for d in final),
            "pass_with_final_gate": sum(
                success(r, k, True) and r[k]["attempts"][-1]["ready"] for r in rows
            ),
            "stages": [
                sum(len(d.get("attempts", [])) == n for d in branches)
                for n in range(1, 4)
            ],
            "mass_absolute_kg": stats(
                [
                    abs(r[k]["estimate"] - r["mass"])
                    for r in rows
                    if "estimate" in r.get(k, {})
                ]
            ),
            "mass_relative": stats(rel),
            "all_including_forced": {
                f: stats(values(f))
                for f in (
                    "gain_error",
                    "angular_error",
                    "line_error",
                    "seconds",
                    "pickup",
                    "error",
                )
            },
            "launched_error": stats(
                [d["error"] for d in branches if "error" in d and not d.get("abstain")]
            ),
            "failures": [r["seed"] for r in rows if not success(r, k)],
        }
    pairs = [
        (r["active"], r["matched"])
        for r in rows
        if all("angular_error" in r.get(k, {}) for k in ("active", "matched"))
    ]
    out["angular_paired"] = {
        "n": len(pairs),
        "active_lower": sum(x["angular_error"] < y["angular_error"] for x, y in pairs),
        "equal": sum(x["angular_error"] == y["angular_error"] for x, y in pairs),
    }
    out["refusals"] = [r["seed"] for r in rows if r.get("active", {}).get("abstain")]
    return out


if __name__ == "__main__":
    print(json.dumps(summary(load()), indent=2))
