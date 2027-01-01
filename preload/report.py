"""From frozen scores and published baselines. One independent unit per seed."""

import json
from collections import Counter
from pathlib import Path

from scipy.stats import binomtest

from ballast.report import BASE as PREVIOUS
from ballast.report import rows as matched
from prism.report import groups, stats

from .bounds import late_count

BASE = Path(__file__).parent


def rows():
    return json.loads((BASE / "scores.json").read_text())


def historical(data):
    old = json.loads((PREVIOUS / "adapt.json").read_text())
    tape = json.loads((PREVIOUS / "shift.json").read_text())
    pairs = [p for p in matched() if p["noise"] == 1]
    for r, p, z, a in zip(data, pairs, tape, old, strict=True):
        for other in (p, z, a):
            assert (other["seed"], other["layout"]) == (r["seed"], r["layout"])
        assert a["kg"] == r["kg"]
        dst = p["worlds"][1 - p["source"]]
        assert r["kind"] == dst["kind"] and r["theta"] == dst["theta"]
        orig = p["ratio_ref"]
        # Invert the matched helper at this same receiver to recover target kg.
        target = dst["extra_kg"] * (1 - orig * dst["theta"]) / (orig - 1)
        h = r["kg"] / target
        k = (1 + h) / (1 + h * r["theta"])
        out = {
            "seed": r["seed"],
            "layout": r["layout"],
            "copied": z["variants"]["same_kg"]["success"],
            "local": a["score"]["success"],
            "seconds": a["seconds"],
            "cycles": len(a["events"]) // 2,
            "k": k,
        }
        if r["layout"] == "far":
            lo, hi = (v["theta"] for v in p["worlds"])
            if hi * k < 1:
                out.update(minimum=late_count(lo, hi, k)[0], light=lo, heavy=hi)
        yield out


def summary(d):
    u = groups(d)

    def passed(group):
        return all(r["score"]["success"] for r in group)

    ok = sum(map(passed, u))
    decisions = [r for r in d if "commit" in r["policy"]]
    scores = [r["score"] for r in d if "final" in r["score"]]
    out = {
        "runs": len(d),
        "seeds": len(u),
        "complete": ok,
        "ci": list(binomtest(ok, len(u)).proportion_ci()),
        "wins": sum(s["success"] for s in scores),
        "outcomes": Counter(r["score"]["reason"] for r in d),
        "seconds": stats([r["seconds"] for r in d]),
        "commits": len(decisions),
        "attempts": Counter(len(r["policy"]["checks"]) for r in decisions),
        "event_counts": Counter(len(r["events"]) for r in d),
        "resolved": sum(
            r["policy"].get("parent") == r["parent_ref"]
            and r["policy"].get("site") == r["site_ref"]
            and r["policy"].get("delay") == r["delay_ref"]
            for r in d
        ),
        "target_abs": stats(
            [abs(1 / (1 + r["policy"]["h"]) - r["theta"]) for r in decisions]
        ),
        "helper_abs": stats(
            [abs(r["policy"]["theta_a"] - r["theta_a"]) for r in decisions]
        ),
        "release_mps": stats([r["events"][1][1] for r in d if len(r["events"]) == 2]),
    }
    out.update(
        {
            k + "_mm": stats([s[k] for s in scores], 1000)
            for k in ("placement", "final", "tube", "peak_drift")
        }
    )
    for key in ("coast", "active"):
        z = [r[key] for r in d if key in r]
        out[key] = {
            "trials": len(z),
            "radius_mm": stats([a for a, b in z], 1000),
            "yaw_rad": stats([b for a, b in z]),
            "inside": sum(a <= 0.00055 and b <= 0.004 for a, b in z),
        }
    if d[0]["group"] != "receiver":
        out["quartets"] = sum(
            passed(r for r in draw if r["kind"] != "tree") for draw in u
        )
        out["trees"] = sum(passed(r for r in draw if r["kind"] == "tree") for draw in u)
    return out


def report(data):
    out = {}
    for group in ("receiver", "regular", "early", "stress"):
        d = [r for r in data if r["group"] == group]
        out[group] = summary(d)
        if group == "receiver":
            a = list(historical(d))
            out[group].update(
                copied=sum(p["copied"] for p in a),
                replan=sum(p["local"] for p in a),
                old_cycles=stats([p["cycles"] for p in a]),
                old_seconds=stats([p["seconds"] for p in a]),
                far_relaxation=[p for p in a if "minimum" in p],
            )
    return out


if __name__ == "__main__":
    print(json.dumps(report(rows()), indent=2, allow_nan=False))
