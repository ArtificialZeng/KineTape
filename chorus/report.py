"""Body-level analysis from scores. No simulator import."""

import json
from pathlib import Path

import numpy as np
from scipy.stats import binomtest

HERE = Path(__file__).parent


def stats(values):
    return np.quantile(values, [0.5, 0.9, 1.0]).tolist() if values else None


def complete(r, arm):
    return max(r["survey"]) <= 2 and r.get(arm, {}).get("success", False)


def arm_stats(rows, arm):
    plans = [r[arm] for r in rows if "deg" in r.get(arm, {})]
    hits = sum(complete(r, arm) for r in rows)
    ci = binomtest(hits, len(rows)).proportion_ci()
    return {
        "bodies": len(rows),
        "planned": len(plans),
        "all_routes": hits,
        "low": ci.low,
        "high": ci.high,
        "all_turns": sum(t["success"] for t in plans),
        "healthy": sum(t["hits"][0] for t in plans),
        "branches": sum(sum(t["hits"]) for t in plans),
        "degrees": stats([max(t["deg"]) for t in plans]),
        "drift": stats([max(t["drift"]) for t in plans]),
        "peak_jump": stats([t["jump"] for t in plans]),
        "total_variation": stats([t["variation"] for t in plans]),
        "simulation_calls": stats([t["calls"] for t in plans if "calls" in t]),
        "prediction_error": stats(
            [max(t["model_error"]) for t in plans if "model_error" in t]
        ),
    }


def group(rows, closed):
    obj = {
        "trees": sum(r.get("tree", False) for r in rows),
        "survey": sum(max(r["survey"]) <= 2 for r in rows),
        "initial_gap": stats([r["gap"] for r in rows]),
        "blind": arm_stats(rows, "blind"),
    }
    if closed:
        for arm in ("nominal", "reverse"):
            obj[arm] = arm_stats(rows, arm)
            wins = sum(complete(r, "blind") and not complete(r, arm) for r in rows)
            losses = sum(not complete(r, "blind") and complete(r, arm) for r in rows)
            obj[arm]["paired"] = {
                "blind_only": wins,
                "other_only": losses,
                "p": binomtest(wins, wins + losses).pvalue if wins + losses else 1.0,
            }
    return obj


def summary():
    obj = {}
    for name in ("matched", "fresh"):
        a = json.loads((HERE / f"{name}.json").read_text())
        obj[name] = {
            kind: group([r for r in a if kind in ("all", r["group"])], name == "fresh")
            for kind in ("all", "serial", "tree")
        }
    obj["rotors"] = {}
    for k, case in json.loads((HERE / "rotors.json").read_text()).items():
        rows = case["rows"]
        obj["rotors"][k] = {
            "cases": len(rows),
            "seconds": case["seconds"],
            "maximum": {
                q: float(max(r[q] for r in rows))
                for q in ("degrees", "return_rad", "rate", "travel", "rpm")
            },
            "gain_degrees_maximum": np.max(
                [r["gain_deg"] for r in rows], axis=0
            ).tolist(),
        }
    obj["robust"] = {}
    cert = json.loads((HERE / "certificate.json").read_text())
    for k, t in json.loads((HERE / "stress.json").read_text()).items():
        obj["robust"][k] = {
            "cases": len(t["rows"]),
            "seconds": t["seconds"],
            "percent": cert[k]["percent"],
            "bound": cert[k]["worst_nanodegrees"] / 1.0e9,
            "nominal_max": max(r["nominal"]["degrees"] for r in t["rows"]),
            "corner_max": max(r["corner"]["degrees"] for r in t["rows"]),
        }
    return obj


if __name__ == "__main__":
    print(json.dumps(summary(), indent=2, allow_nan=False))
