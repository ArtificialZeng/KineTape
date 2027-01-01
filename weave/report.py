"""Score saved experiments without the dynamics engine."""

import json
from pathlib import Path

import numpy as np
from scipy.stats import binomtest


def win(r, a="early"):
    return a in r and r[a]["status"] == "stop" and r[a]["error"] <= 0.001


def veto_pass(r):
    if "early" not in r:
        return False
    arm = r["early"]
    return arm["status"] == "stop" and arm["trace"][-1][2] + arm["reserve"] <= 0.001


def identified(d, path, theta):
    return d["path"] == path and abs(d["theta"] - theta) <= 0.01


def summary(rows):
    n = len(rows)
    B = [r for r in rows if "predicted" in r]
    C = [r for r in B if "theta" in r["early"]]

    def med(seq):
        return float(np.median(seq)) if len(seq) else None

    def count(f):
        return sum(int(f(r)) for r in B)

    def body(r):
        return r["predicted"] == r["parent"]

    def complete(r):
        return body(r) and identified(r, r["early"]["path"], r["early"]["theta"])

    def arm(a):
        k = count(lambda r: win(r, a))
        return {
            "wins": k,
            "ci": list(binomtest(k, n).proportion_ci()),
            "budget": count(lambda r: r[a]["status"] == "budget"),
            "load_refusal": count(lambda r: r[a]["status"] == "load"),
            "false_stops": count(lambda r: r[a]["status"] == "stop" and not win(r, a)),
            "prefix_mm": med([1000 * r[a]["early_error"] for r in B]),
            "error_mm": med([1000 * r[a]["error"] for r in B if "theta" in r[a]]),
        }

    e = count(lambda r: win(r) and not win(r, "late"))
    l = count(lambda r: win(r, "late") and not win(r))
    diff = [1000 * (r["late"]["early_error"] - r["early"]["early_error"]) for r in B]
    return {
        "n": n,
        "empty_refusal": n - len(B),
        "empty_s": rows[0]["empty"] * 0.002,
        "tree": count(body),
        "center_mm": med([r["center_error"] * 1000 for r in B]),
        "angle_deg": med([x for r in B for x in r["angles"]]),
        "projected": count(
            lambda r: identified(r, r["projected"][1], r["projected"][0])
        ),
        "unprojected": count(
            lambda r: identified(r, r["unprojected"][1], r["unprojected"][0])
        ),
        "closer": sum(x > 0 for x in diff),
        "ties": sum(x == 0 for x in diff),
        "gain_mm": med(diff),
        "early": arm("early"),
        "late": arm("late"),
        "early_only": e,
        "late_only": l,
        "paired_p": binomtest(e, l + e).pvalue if l + e else 1.0,
        "committed": len(C),
        "path": sum(int(r["path"] == r["early"]["path"]) for r in C),
        "mass": sum(int(abs(r["early"]["theta"] - r["theta"]) <= 0.01) for r in C),
        "mass_error": med([abs(r["early"]["theta"] - r["theta"]) for r in C]),
        "axis_deg": med([r["early"]["axis_error"] for r in C if r["step"]]),
        "tree_path_mass": sum(int(complete(r)) for r in C),
        "all": sum(int(complete(r) and win(r)) for r in C),
        "commit_s": med([r["early"]["history"][-1][0] * 0.002 for r in C]),
        "mission_s": med([r["early"]["time"] + r["empty"] * 0.002 for r in C]),
        "route_mm": med([r["early"]["distance"] * 1000 for r in C]),
        "peak_mm": med([r["early"]["peak"] * 1000 for r in C]),
        "accepted_correct": count(lambda r: veto_pass(r) and win(r)),
        "accepted_false": count(lambda r: veto_pass(r) and not win(r)),
        "max_switch_speed": max((r["speed"] for r in B), default=None),
        "max_home_error": max((r["home"] for r in B), default=None),
    }


def aggregate(data):
    return {
        g: summary([d for d in data if d["group"] == g])
        for g in dict.fromkeys(r["group"] for r in data)
    }


if __name__ == "__main__":
    print(
        json.dumps(
            aggregate(json.loads(Path("weave/scores.json").read_text())), indent=2
        )
    )
