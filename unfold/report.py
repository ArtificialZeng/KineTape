"""Summarize the frozen cohorts without re-running their dynamics."""

import json
from collections import Counter
from math import comb
from pathlib import Path
from statistics import median

HERE = Path(__file__).parent
PLANS = ["open", "random", "null", "volume"]


def read(name):
    return json.loads((HERE / f"{name}.json").read_text())


def compare(rows, key, reference, field):
    pairs = [
        (r[key][field], r[reference][field])
        for r in rows
        if field in r[key] and field in r[reference]
    ]
    tol = 1e-14 if field == "minimum" else 1e-12 if field == "sigma" else 0.0
    a = sum(x - y > tol for x, y in pairs)
    b = sum(y - x > tol for x, y in pairs)
    p = min(1.0, 2 * sum(comb(a + b, i) for i in range(min(a, b) + 1)) / 2 ** (a + b))
    return {"win": a, "loss": b, "tie": len(pairs) - a - b, "p": p}


def stats(rows, key):
    ds = [r[key] for r in rows]
    committed = [x for x in ds if x.get("commit")]
    result = {
        "pass": sum(x["pass"] for x in ds),
        "commit": len(committed),
        "wrong": [
            r["seed"]
            for r in rows
            if r[key].get("commit") and not r[key]["forced"]["ok"]
        ],
        "declined": len(ds) - len(committed),
        "available": sum("forced" in x for x in ds),
        "forced": sum(x.get("forced", {}).get("ok", False) for x in ds),
        "errors": dict(Counter(x["error"] for x in ds if "error" in x)),
    }
    if key in PLANS:
        result.update(
            lift_pass=sum(x.get("lift_ok", False) for x in ds),
            corrections=sum(x.get("delivered", False) for x in ds),
            measured=sum("minimum" in x for x in ds),
        )
        for field in ("minimum", "sigma", "lift"):
            result[field] = median(x[field] for x in ds if field in x)
    return result


def group(rows):
    result = {
        "n": len(rows),
        "rank": dict(Counter(str(r["rank"]) for r in rows)),
        "exact_event": sum(r["estimated"] == r["event"] for r in rows),
        "pull_alarm": sum(r["pull"] is not None for r in rows),
        "exact_order": sum(r["path"] == r.get("order") for r in rows),
        "reduced": sum(r.get("reduced", False) for r in rows),
        "error": dict(Counter(r["error"] for r in rows if "error" in r)),
        "pose_median_mm": median(r["pose_mm"] for r in rows if "pose_mm" in r),
        "pose_median_deg": median(r["pose_deg"] for r in rows if "pose_deg" in r),
        "pose_vs_legacy": compare(rows, "pose", "legacy", "pass"),
    }
    for k in ["pose", "legacy", *PLANS]:
        result[k] = stats(rows, k)
    for k in PLANS[1:]:
        result["open_vs_" + k] = {
            f: compare(rows, "open", k, f) for f in ("minimum", "sigma", "pass")
        }
    return result


def report(rows):
    assert [r["seed"] for r in rows] == list(range(840200, 840280))
    return {
        name: group([r for r in rows if r["family"] == name])
        for name in ["aligned", "natural"]
    }


if __name__ == "__main__":
    print(json.dumps(report(read("scores")), indent=2, allow_nan=False))
