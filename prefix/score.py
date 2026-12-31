"""Aggregate the preregistered comparisons from saved predictions. No raw data needed."""

import json
import statistics as st
from pathlib import Path

METHODS = ("closed", "raw", "position", "torque", "constant", "oracle")
EPS = ("0.04", "0.08", "0.16")


def summarize(errors, radius):
    return {
        "n": len(errors),
        "mae": st.mean(errors) if errors else None,
        "pass": sum(x <= radius for x in errors),
        "max": max(errors, default=None),
    }


def curve(trials, s):
    mass = {k: [] for k in METHODS if k != "oracle"}
    work = {k: [] for k in METHODS}
    for trial in trials:
        obs = next((h for h in trial["history"] if h["s"] == s), None)
        if obs is None:
            continue
        m = trial["grams"]
        for k, est in obs["mass"].items():
            if est is not None:
                mass[k].append(abs(est - m))
        if obs["remaining"] is None:
            continue
        for k, est in obs["forecast"].items():
            if est is not None:
                work[k].append(abs(est - obs["remaining"]))
        # Recover reference slope from the two-dimensional affine readout.
        pivot = max(
            (k for k, v in obs["mass"].items() if v is not None),
            key=lambda k: abs(obs["mass"][k] - 400),
        )
        if obs["mass"][pivot] != 400:
            center = obs["forecast"]["constant"]
            slope = (obs["forecast"][pivot] - center) / (obs["mass"][pivot] - 400)
            work["oracle"].append(abs(center + (m - 400) * slope - obs["remaining"]))
    return {
        "s": s,
        "mass": {k: summarize(v, 50) for k, v in mass.items()},
        "work": {k: summarize(v, 0.25) for k, v in work.items()},
    }


def decision(trial, eps, task):
    m = trial["grams"]
    worst = 0
    for h in trial["history"]:
        lo, hi = h["bounds"][eps]
        r = (m - 200) / 400
        worst = max(
            worst, abs(h["left"] - r * h["d"]), abs(h["right"] - (r - 1) * h["d"])
        )
        if lo > hi:
            return {"reason": "conflict", "s": h["s"], "worst": worst}
        if task == "threshold" and (lo > 350 or hi < 350):
            correct = (lo > 350) == (m > 350)
        elif task == "precision" and hi - lo <= 100:
            correct = abs((lo + hi) / 2 - m) <= 50
        else:
            continue
        return {
            "reason": "pass" if correct else "error",
            "s": h["s"],
            "lo": lo,
            "hi": hi,
            "covers": lo <= m <= hi,
            "worst": worst,
        }
    return {"reason": "unresolved", "worst": worst}


def stops(trials, eps, task):
    rows = [decision(t, eps, task) for t in trials]
    ready = [r for r in rows if "covers" in r]
    return {
        **{
            k: sum(r["reason"] == k for r in rows)
            for k in ("pass", "error", "conflict", "unresolved")
        },
        "covered": sum(r["covers"] for r in ready),
        "violations_at_stop": sum(r["worst"] > float(eps) for r in ready),
        "median_s": st.median(r["s"] for r in ready) if ready else None,
    }


def report(trials):
    groups = {
        "all": trials,
        "official": [t for t in trials if t["key"].startswith("test/")],
        "interior": [t for t in trials if 200 < t["grams"] < 600],
    }
    return {
        k: {
            "n": len(g),
            "finished": sum(t["complete"] for t in g),
            "curve": [curve(g, i / 20) for i in range(2, 19)],
            "stops": {
                task: {e: stops(g, e, task) for e in EPS}
                for task in ("threshold", "precision")
            },
        }
        for k, g in groups.items()
    }


if __name__ == "__main__":
    print(json.dumps(report(json.loads(Path("traces.json").read_text())), indent=1))
