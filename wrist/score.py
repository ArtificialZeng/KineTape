"""Keep refused plans, physical delivery and body identification separate."""

import json
import sys
from pathlib import Path
from statistics import median

import numpy as np

from .design import AXIS

ROOT = Path(__file__).resolve().parent
NAMES = ("ordered", "averaged", "linear", "reverse", "magnitude", "early")


def load(folder=ROOT / "data"):
    return [json.loads(f.read_text()) for f in sorted(Path(folder).glob("*.json"))]


def branch(d, name):
    b = d["branches"].get(name, {})
    return d["branches"][b["reuse"]] if "reuse" in b else b


def delivery(b):
    return all(
        b.get(k, 1) <= t
        for k, t in (
            ("orientation", 0.030),
            ("dock", 0.003),
            ("offset", 0.004),
            ("parking", 0.010),
        )
    )


def identification(d, r):
    chain = [d["off"][j] for j in r["order"]] if r else []
    result = {
        "chain": chain,
        "ordered": chain == d["chain"],
        "support": set(chain) == set(d["chain"]),
        "error": None,
        "contained": False,
    }
    if not result["support"]:
        return result
    ids = [d["off"].index(k) for k in d["chain"]]
    W = np.array(r["W"])[ids]
    true = np.array(d["axes"])
    delta = np.linalg.norm(W - true, axis=1)
    sig = np.array(r["sig"])[ids]
    ellipsoid = np.linalg.norm(delta / np.hypot(sig, AXIS))
    width = 0.018 + 2 * sig / np.linalg.norm(W, axis=1)
    D = np.array(r["D"])[ids]
    low, high = D / (1 + width), D / np.maximum(0.1, 1 - width)
    admissible = all(high[i] >= max(low[i:]) for i in range(len(ids)))
    result.update(
        error=float(max(delta / np.linalg.norm(true, axis=1))),
        contained=bool(ellipsoid <= 2 and admissible),
        ellipsoid=float(ellipsoid),
        admissible=bool(admissible),
    )
    return result


def row(d):
    carrier = d.get("path") == d.get("order")
    prefix = (
        carrier
        and d.get("ready", False)
        and d.get("pickup", 1) <= 0.002
        and abs(d.get("estimate", -1) / d["mass"] - 1) <= 0.05
    )
    reads = d["reads"]
    last = reads[-1] if reads else {}
    first = reads[0] if reads else {}
    r = {
        "seed": d["seed"],
        "parallel": d["parallel"],
        "carrier": carrier,
        "prefix": prefix,
        "repair": any("replaced" in t for t in d.get("attempts", [])),
        "tilts": max(0, len(reads) - 1),
        "failure": d.get("failure"),
        "start": identification(d, first),
        "final": identification(d, last),
    }
    for name in NAMES:
        b = branch(d, name)
        m = r["start" if name == "early" else "final"]
        physical = delivery(b)
        r[name] = {
            "success": prefix and m["ordered"] and m["error"] <= 0.05 and physical,
            "physical": physical,
            "completed": "orientation" in b,
            "failure": b.get("failure")
            or (None if "orientation" in b else d.get("failure")),
        }
    b = branch(d, "ordered")
    r.update(
        approved=last.get("enough", False),
        multiple=last.get("choices", 0) > 1,
        ideal_miss=b["ideal"] > last["risk"] + 1.0e-9 if "ideal" in b else None,
        actual_miss=b["orientation"] > last["risk"] if "orientation" in b else None,
    )
    return r


def stats(xs):
    return {"n": len(xs), "median": median(xs), "max": max(xs)} if xs else {"n": 0}


def score(ds):
    rows = [row(d) for d in ds]
    summary = {}
    for key, parallel in (("total", None), ("spatial", False), ("parallel", True)):
        records = [r for r in rows if parallel is None or r["parallel"] == parallel]
        subset = [d for d in ds if parallel is None or d["parallel"] == parallel]
        s = summary[key] = {
            k: sum(bool(r[k]) for r in records)
            for k in (
                "carrier",
                "prefix",
                "repair",
                "approved",
                "multiple",
                "ideal_miss",
                "actual_miss",
            )
        }
        s["n"] = len(records)
        for phase in ("start", "final"):
            s[phase] = {
                k: sum(r[phase][k] for r in records)
                for k in ("support", "ordered", "contained")
            }
            s[phase]["max_vector_error"] = stats(
                [r[phase]["error"] for r in records if r[phase]["support"]]
            )
        s["stops"] = [
            sum(r["approved"] and r["tilts"] == j for r in records) for j in (0, 1, 2)
        ]
        s["disagreement"] = sum(r["approved"] and r["multiple"] for r in records)
        for name in NAMES:
            t = s[name] = {
                k: sum(r[name][k] for r in records)
                for k in ("completed", "physical", "success")
            }
            t["angle"] = stats(
                [
                    branch(d, name)["orientation"]
                    for d in subset
                    if "orientation" in branch(d, name)
                ]
            )
            t["gains"] = sum(
                r["ordered"]["physical"] and not r[name]["physical"] for r in records
            )
            t["losses"] = sum(
                r[name]["physical"] and not r["ordered"]["physical"] for r in records
            )
    summary["results"] = rows
    return summary


if __name__ == "__main__":
    print(json.dumps(score(load(*sys.argv[1:])), indent=2, allow_nan=False))
