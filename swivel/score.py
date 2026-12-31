"""Keep every attempted body. Count physical outcomes and model failures separately."""

import json
import sys
from pathlib import Path
from statistics import median

from .design import EPS

ROOT = Path(__file__).resolve().parent
NAMES = ("active", "fixed", "uniform")


def load(folder=ROOT / "data"):
    return [json.loads(f.read_text()) for f in sorted(Path(folder).glob("*.json"))]


def row(d):
    r = {
        "seed": d["seed"],
        "order": d.get("order") == d["path"],
        "tree": d.get("parents") == d["truth"],
        "ready": d.get("ready", False),
        "repaired": any(len(h) > 1 for _, h in d["checks"]) if "checks" in d else False,
        "pickup": d.get("pickup", 1) <= 0.002,
        "mass": abs(d.get("estimate", -1) - d["mass"]) <= 0.05 * d["mass"],
        "failure": d.get("failure"),
    }
    prefix = all(r[k] for k in ("order", "ready", "pickup", "mass"))
    for mode in NAMES:
        b = d["branches"].get(mode, {})
        records = d.get("readings", []) + b.get("readings", [])
        drive = b.get("drive") == d["output"]
        residual = []
        if d["output"] in d.get("off", []):
            j = d["off"].index(d["output"])
            residual = [abs(t["turn"] - d["ratio"] * t["cmd"][j]) for t in records]
        gerr = abs(b["gain"] / d["ratio"] - 1) if drive else None
        identified = bool(drive and gerr <= 0.05)
        physical = (
            b.get("yaw_error", 1) <= 0.030
            and b.get("dock_error", 1) <= 0.003
            and b.get("position_error", 1) <= 0.004
            and b.get("parking", 1) <= 0.01
        )
        r[mode] = {
            "success": prefix and identified and physical,
            "physical": physical,
            "drive": drive,
            "identified": identified,
            "relative_gain_error": gerr,
            "queries": len(records),
            "read_errors": residual,
            "violation": any(x > EPS for x in residual),
            "completed": "yaw_error" in b,
            "failure": b.get("failure"),
        }
    return r


def compare(ds, name):
    table = {}
    for k in ("cost", "effort", "travel"):
        a = [d["branches"]["active"][k] for d in ds]
        b = [d["branches"][name][k] for d in ds]
        table[k] = {
            "active_sum": sum(a),
            "other_sum": sum(b),
            "lower": sum(x < y for x, y in zip(a, b, strict=True)),
            "saving": 1 - sum(a) / sum(b) if b else None,
        }
    return {"n": len(ds), **table}


def score(ds):
    rows = [row(d) for d in ds]
    s = {
        k: sum(r[k] for r in rows)
        for k in ("order", "tree", "ready", "pickup", "mass", "repaired")
    }
    s.update(n=len(ds), common=sum("readings" in d for d in ds))
    for name in NAMES:
        entries = [r[name] for r in rows]
        t = s[name] = {
            k: sum(r[k] for r in entries)
            for k in (
                "drive",
                "identified",
                "physical",
                "success",
                "completed",
                "violation",
            )
        }
        errors = [x for r in entries for x in r["read_errors"]]
        t.update(readings=len(errors), outside=sum(x > EPS for x in errors))
        for count in (2, 3):
            t[str(count) + "_read_success"] = sum(
                r["success"] and r["queries"] == count for r in entries
            )
        for k in (
            "yaw_error",
            "dock_error",
            "position_error",
            "parking",
            "slip",
            "cost",
            "effort",
            "travel",
        ):
            values = [
                d["branches"][name][k] for d in ds if k in d["branches"].get(name, {})
            ]
            if values:
                t[k] = {"n": len(values), "median": median(values), "max": max(values)}
        gains = [r["relative_gain_error"] for r in entries if r["drive"]]
        if gains:
            t["median_gain_error"] = median(gains)
    s["contrasts"] = {}
    for name in NAMES[1:]:
        pairs = [
            d
            for d, r in zip(ds, rows, strict=True)
            if r["active"]["success"] and r[name]["success"]
        ]
        s["contrasts"][name] = compare(pairs, name)
    s["results"] = rows
    return s


if __name__ == "__main__":
    print(json.dumps(score(load(*sys.argv[1:])), indent=2, allow_nan=False))
