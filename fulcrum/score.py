"""Score whole episodes, including abstentions. Audit the assumed error model."""

import json
import sys
from pathlib import Path
from statistics import median

from .design import ETA, ZETA

ROOT = Path(__file__).resolve().parent
NAMES = ("aligned", "fixed", "early")


def load(folder=ROOT / "data"):
    return [json.loads(f.read_text()) for f in sorted(Path(folder).glob("*.json"))]


def branch(d, name):
    b = d["branches"].get(name, {})
    return d["branches"][b["reuse"]] if "reuse" in b else b


def covered(t, g):
    """Could one shared scale and bounded additive errors explain ALL ports?"""
    lo, hi = sorted(t["scale"] * x for x in (1.0 - ZETA, 1.0 + ZETA))
    for a, y in zip(g, t["y"], strict=True):
        if a == 0:
            if abs(y) > ETA:
                return False
        else:
            x, z = sorted(((y - ETA) / a, (y + ETA) / a))
            lo, hi = max(lo, x), min(hi, z)
    return lo <= hi


def row(d):
    r = {
        "seed": d["seed"],
        "order": d.get("order") == d["path"],
        "ready": d.get("ready", False),
        "pickup": d.get("pickup", 1.0) <= 0.002,
        "mass": abs(d.get("estimate", -1.0) / d["mass"] - 1) <= 0.05,
        "drives": sum(a != 0 for a in d["transmission"]),
        "failure": d.get("failure"),
    }
    prefix = all(r[k] for k in ("order", "ready", "pickup", "mass"))
    g = [d["transmission"][j] for j in d.get("off", [])]
    for name in NAMES:
        b = branch(d, name)
        reads = b.get("reads", [])
        correct = (
            "gain" in b
            and sum(a != 0 for a in g) == r["drives"]
            and all(
                (a == h == 0 or a * h > 0) for a, h in zip(g, b["gain"], strict=True)
            )
        )
        error = (
            max(abs(h / a - 1.0) for a, h in zip(g, b["gain"], strict=True) if a)
            if correct
            else None
        )
        identified = correct and error <= 0.05
        physical = all(
            b.get(k, 1.0) <= tol
            for k, tol in zip(
                ("yaw_error", "dock_error", "position_error", "parking"),
                (0.030, 0.003, 0.004, 0.010),
                strict=True,
            )
        )
        ideal = None
        if "command" in b:
            ideal = abs(
                sum(a * x for a, x in zip(g, b["command"], strict=True)) - d["turn"]
            )
        r[name] = {
            "success": prefix and identified and physical,
            "physical": physical,
            "support": correct,
            "identified": identified,
            "gain_error": error,
            "completed": "yaw_error" in b,
            "failure": b.get("failure"),
            "reads": len(reads),
            "covered": [covered(t, g) for t in reads],
            "ideal_error": ideal,
            "radius_miss": ideal > b["radius"] + 1.0e-11 if "radius" in b else None,
            "physical_miss": b["yaw_error"] > b["radius"]
            if "radius" in b and "yaw_error" in b
            else None,
        }
    return r


def stats(xs):
    if xs:
        return {"n": len(xs), "median": median(xs), "max": max(xs)}
    return {"n": 0}


def score(ds):
    rows = [row(d) for d in ds]
    s = {k: sum(r[k] for r in rows) for k in ("order", "ready", "pickup", "mass")}
    s.update(
        n=len(ds),
        multi=sum(r["drives"] > 1 for r in rows),
        loaded=sum("off" in d for d in ds),
    )
    for name in NAMES:
        entries = [r[name] for r in rows]
        t = s[name] = {
            k: sum(bool(f[k]) for f in entries)
            for k in (
                "support",
                "identified",
                "completed",
                "physical",
                "success",
                "reads",
                "radius_miss",
                "physical_miss",
            )
        }
        t["reads"] = sum(f["reads"] for f in entries)
        t["outside"] = sum(x is False for f in entries for x in f["covered"])
        t["accepted_outside"] = sum(
            "radius" in branch(d, name) and not f["covered"][-1]
            for d, f in zip(ds, entries, strict=True)
        )
        t["multi_success"] = sum(r["drives"] > 1 and r[name]["success"] for r in rows)
        t["first"] = sum(f["reads"] == 1 and f["success"] for f in entries)
        t["second"] = sum(f["reads"] == 2 for f in entries)
        t["gain_error"] = stats([f["gain_error"] for f in entries if f["support"]])
        bs = [branch(d, name) for d in ds]
        for k in (
            "yaw_error",
            "dock_error",
            "position_error",
            "slip",
            "cost",
            "radius",
        ):
            t[k] = stats([b[k] for b in bs if k in b])
        t["drift"] = stats([b["reads"][-1]["drift"] for b in bs if b.get("reads")])
        t["first_signal"] = stats(
            [abs(b["reads"][0]["scale"]) for b in bs if b.get("reads")]
        )
    s["results"] = rows
    return s


if __name__ == "__main__":
    print(json.dumps(score(load(*sys.argv[1:])), indent=2, allow_nan=False))
