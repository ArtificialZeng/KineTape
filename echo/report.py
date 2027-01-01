"""No simulator required. Exact paired sign tests count robot seeds once."""

import json
from math import comb
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
NAMES = ("echo", "passive", "polynomial", "previous")
GROUPS = ("individual", "coupled", "clean", "development")


def compare(rows, other):
    a = sum(r["echo"]["pass"] and not r[other]["pass"] for r in rows)
    b = sum(not r["echo"]["pass"] and r[other]["pass"] for r in rows)
    p = min(1.0, 2 * sum(comb(a + b, i) for i in range(min(a, b) + 1)) / 2 ** (a + b))
    return {"win": a, "loss": b, "tie": len(rows) - a - b, "p": p}


def middle(values):
    a = list(values)
    return median(a) if a else None


def summary(rows):
    result = {
        "n": len(rows),
        "event": sum(r["estimated"] == r["event"] for r in rows),
        "pull": sum(r["pull"] is not None for r in rows),
        "max_prefix": max(r.get("prefix", 0.0) for r in rows),
        "median_goal_mm": middle(r["distance"] for r in rows if "distance" in r),
        "failed": [r["name"] for r in rows if not r["echo"]["pass"]],
        "wrong": [
            r["name"]
            for r in rows
            if not r["echo"]["pass"] and r["echo"]["status"] == "sent"
        ],
    }
    for key in ("active_gap", "passive_gap"):
        result[key] = [middle(r[key][i] for r in rows if key in r) for i in (0, 1)]
    for key in NAMES:
        if rows[0]["family"] == "development" and key != "echo":
            continue
        v = [r[key] for r in rows]
        sent = [w for w in v if w["status"] == "sent"]
        fitted = [w for w in v if "order" in w]
        result[key] = {
            "success": sum(w["pass"] for w in v),
            "wrong": sum(not w["pass"] for w in sent),
            "sent": len(sent),
            "noncommit": len(v) - len(sent),
            "decline": sum(w["status"] == "decline" for w in v),
            "forced": sum(w["physical"] for w in v),
            "fits": len(fitted),
            "exact": sum(w["exact"] for w in fitted),
            "equivalent": sum(w["equivalent"] for w in fitted),
            "ideal": sum(w["ideal"]["ok"] for w in fitted),
            "mass_pct": middle(100 * w["mass_error"] for w in fitted),
            "spin": middle(w["spin_error"] for w in fitted),
            "mm": middle(w["mm"] for w in sent),
            "deg": middle(w["deg"] for w in sent),
            "transfer_ms": middle(w["ticks"] for w in sent),
        }
        if key in ("passive", "polynomial"):
            result[key]["vs_echo"] = compare(rows, key)
    return result


def report(rows):
    return {k: summary([r for r in rows if r["family"] == k]) for k in GROUPS}


if __name__ == "__main__":
    print(
        json.dumps(
            report(json.loads((HERE / "scores.json").read_text())),
            indent=2,
            allow_nan=False,
        )
    )
