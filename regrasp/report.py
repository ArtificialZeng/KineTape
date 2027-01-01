"""Seed-level denominators first. Each new attachment is a paired diagnostic."""

import json
from collections import Counter
from pathlib import Path

from scipy.stats import binomtest

from prism.report import groups, stats

BASE = Path(__file__).parent
ARMS = ("active", "pose", "original", "fixed")


def rows():
    return json.loads((BASE / "scores.json").read_text())


def win(r, name):
    return r.get(name, {}).get("success", False)


def complete(r, name="active"):
    return r["score"]["success"] and all(win(t, name) for t in r.get("unseen", []))


def intervention(tasks, name):
    data = [x[name] for x in tasks if name in x]
    out = {
        "passed": sum(d["success"] for d in data),
        "ran": len(data),
        "total": len(tasks),
        "error_mm": stats([d["error"] for d in data], 1000),
        "yaw_rad": stats([d["yaw"] for d in data]),
    }
    if name == "active":
        out.update(
            slide=stats([d["slide"] for d in data]),
            declined=Counter(
                x.get("reason", "no model") for x in tasks if name not in x
            ),
        )
    return out


def summary(data):
    units = groups(data)
    fitted = [r for r in data if "commit" in r["policy"]]
    active = [r for r in data if "loss" in r["exchange"]]
    cross = [r for r in active if r["other_ref"] >= 0]
    paths = [r["score"] for r in data if "final" in r["score"]]
    accepted = [r for r in cross if "other" in r["policy"]]
    first = sum(
        all(r["score"]["success"] for r in u if r["layout"] != "tree") for u in units
    )
    whole = sum(all(complete(r) for r in u) for u in units)
    quartet = sum(all(complete(r) for r in u if r["layout"] != "tree") for u in units)
    tree = [r for r in data if r["layout"] == "tree"]
    out = {
        "runs": len(data),
        "seeds": len(units),
        "first": sum(r["score"]["success"] for r in data),
        "first_quartets": first,
        "joint": sum(map(complete, data)),
        "joint_quartets": quartet,
        "all": whole,
        "quartet_ci": list(binomtest(quartet, len(units)).proportion_ci()),
        "all_ci": list(binomtest(whole, len(units)).proportion_ci()),
        "outcomes": Counter(r["score"]["reason"] for r in data),
        "transfers": len(active),
        "commits": len(fitted),
        "structure": sum(
            all(
                r[k + "_ref"] == r["policy"].get(k) for k in ("parent", "delay", "site")
            )
            for r in data
        ),
        "accepted_cross": len(accepted),
        "correct_cross": sum(r["policy"]["other"] == r["other_ref"] for r in accepted),
        "prefixes": Counter(len(r["policy"]["checks"]) for r in accepted),
        "target_err": stats(
            [abs(1 / (1 + r["policy"]["h"]) - r["theta"]) for r in fitted]
        ),
        "stroke_mm": stats([r["stroke_mm"] for r in fitted]),
        "mass_rel": stats([r["mass_rel"] for r in fitted]),
        "nonpositive_mass": sum(min(r["policy"]["mass"]) <= 0 for r in fitted),
        "final_mm": stats([s["final"] for s in paths], 1000),
        "tube_mm": stats([s["tube"] for s in paths], 1000),
        "seconds": stats([r["seconds"] for r in data]),
        "gap_mm": stats([r["exchange"]["gap"] for r in active], 1000),
        "speed_mps": stats([r["exchange"]["speed"] for r in cross]),
        "momentum": stats([r["exchange"]["momentum"] for r in active]),
        "jump_m": stats([r["exchange"]["pose_gap"] for r in active]),
        "loss": stats([r["exchange"]["loss"] for r in active]),
    }
    if tree:
        out.update(
            first_tree=sum(r["score"]["success"] for r in tree),
            joint_tree=sum(map(complete, tree)),
            tree_transfers=sum("loss" in r["exchange"] for r in tree),
        )
    if "unseen" in data[0]:
        tasks = [t for r in data for t in r["unseen"]]
        out["unseen"] = {s: intervention(tasks, s) for s in ARMS}
        out["all_supports"] = sum(
            all(win(t, "active") for t in r["unseen"]) for r in data
        )
        out["all_chain_supports"] = sum(
            all(
                win(t, "active")
                for r in u
                if r["layout"] != "tree"
                for t in r["unseen"]
            )
            for u in units
        )
    return out


def report(data):
    out = {
        label: summary([r for r in data if r["group"] == label])
        for label in ("regular", "stress", "adjacent", "opposite", "same", "short")
    }
    for layout in ("near", "far"):
        ids = {r["seed"] for r in data if r["group"] == "short"}
        out[layout] = {}
        for label in ("regular", "short"):
            d = [
                r
                for r in data
                if r["group"] == label and r["layout"] == layout and r["seed"] in ids
            ]
            out[layout][label] = {
                "runs": len(d),
                "transfers": sum("loss" in r["exchange"] for r in d),
                "passed": sum(r["score"]["success"] for r in d),
            }
    return out


def forecast(data):
    result = {}
    for label in ("regular", "stress"):
        d = [r for r in data if r["group"] == label]
        line = {
            "trials": len(d),
            "declines": Counter(r["reason"] for r in d if "reason" in r),
        }
        for name in ("predicted", "unchanged"):
            available = [r[name] for r in d if name in r]
            line[name] = {
                "simulated": len(available),
                "passed": sum(r["success"] for r in available),
                "position_mm": stats([r["peak"] for r in available], 1000),
                "yaw_rad": stats([r["yaw"] for r in available]),
                "slide": stats([r["slide"] for r in available]),
                "whole_seeds": sum(all(win(r, name) for r in u) for u in groups(d)),
            }
        result[label] = line
    return result


if __name__ == "__main__":
    out = report(rows())
    out["forecast"] = forecast(json.loads((BASE / "forecast.json").read_text()))
    print(json.dumps(out, indent=2, allow_nan=False))
