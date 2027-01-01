"""Summarize archived outcomes at the level of pairs."""

import json
from collections import Counter
from math import comb
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
TWINS = ("slow", "fast")
NAMES = ("active", "frozen", "swapped", "direct", "diagonal", "quiet", "threshold")


def ok(world, method):
    return (
        world.get("threshold", False)
        if method == "threshold"
        else world[method]["pass"]
    )


def both(row, method):
    return all(ok(row[k], method) for k in TWINS)


def sign(rows, other):
    a = sum(both(r, "active") and not both(r, other) for r in rows)
    b = sum(not both(r, "active") and both(r, other) for r in rows)
    p = min(1.0, 2 * sum(comb(a + b, i) for i in range(min(a, b) + 1)) / 2 ** (a + b))
    return {"win": a, "loss": b, "tie": len(rows) - a - b, "p": p}


def describe(rows):
    worlds = [r[k] for r in rows for k in TWINS]
    strokes = [s for w in worlds for s in w.get("axes", {}).values()]
    certified = [r for r in rows if r.get("tube_lower", 0) > 0.5]
    data = {
        "pairs": len(rows),
        "events": sum(r["estimated"] == r["event"] for r in rows),
        "pull_alarms": sum(r["pull"] is not None for r in rows),
        "max_prefix": max(r["prefix_max"] for r in rows),
        "orders": sum(r.get("order") == r["path"] for r in rows),
        "errors": dict(Counter(r["error"] for r in rows if "error" in r)),
        "certificate": len(certified),
        "both_certified": sum(both(r, "active") for r in certified),
        "median_distance_mm": median(r["distance"] for r in rows if "distance" in r),
        "failures": [r["seed"] for r in rows if not both(r, "active")],
        "ticks_median": median(w.get("ticks", 0) for w in worlds),
        "ticks_max": max(w.get("ticks", 0) for w in worlds),
        "quiet_ticks_median": median(w.get("quiet_ticks", 0) for w in worlds),
        "strokes": len(strokes),
        "knots": sum(t["n"] for t in strokes),
        "outside_eps": sum(t["over"] for t in strokes),
        "outside_budget": sum(not t["inside"] for t in strokes),
        "max_sample_error": max(t["max"] for t in strokes),
        "median_stroke_error": median(t["err"] for t in strokes),
        "max_stroke_error": max(t["err"] for t in strokes),
        "max_final_tail": max(t["tail"] for t in strokes),
        "median_changed_end_gap": median(
            abs(r["slow"]["end"] - r["fast"]["end"])
            for r in rows
            if all("end" in r[k] for k in TWINS)
        ),
    }
    if any("lower" in r for r in rows):
        for k in ("lower", "tube_lower"):
            a = [r[k] for r in rows if k in r]
            data[k] = {"min": min(a), "median": median(a), "max": max(a)}
        data["unresolved"] = [r["seed"] for r in rows if r not in certified]
    for method in NAMES:
        rr = {
            "both": sum(both(r, method) for r in rows),
            "individual": sum(ok(w, method) for w in worlds),
        }
        if method != "threshold":
            outcomes = [w[method] for w in worlds]
            sent = [u for u in outcomes if u["sent"]]
            rr.update(
                sent=len(sent),
                physical=sum(u.get("physical", False) for u in outcomes),
                wrong=sum(not u["physical"] for u in sent),
                missing=sum("mm" not in u for u in outcomes),
            )
            if sent:
                for k in ("mm", "deg", "tube"):
                    rr[k] = median(u[k] for u in sent)
        if method != "active":
            rr["active_vs"] = sign(rows, method)
        data[method] = rr
    return data


def report(rows):
    assert len({r["seed"] for r in rows}) == 72
    assert [r["seed"] for r in rows[48:]] == list(range(1254200, 1254224))
    assert [r["family"] for r in rows] == ["three"] * 48 + ["varied"] * 24
    return {
        f: describe([r for r in rows if r["family"] == f]) for f in ("three", "varied")
    }


if __name__ == "__main__":
    print(
        json.dumps(
            report(json.loads((HERE / "scores.json").read_text())),
            indent=2,
            allow_nan=False,
        )
    )
