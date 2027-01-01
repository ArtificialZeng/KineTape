"""Keep matched bodies together. Report continuous outcomes on named subsets."""

import json
from collections import Counter
from math import comb
from pathlib import Path

from cove.report import center, groups

BASE = Path(__file__).parent
MODES = ("beam", "frozen", "pinv", "neutral", "chord")


def rows():
    return json.loads((BASE / "scores.json").read_text())


def sign(a, b):
    return min(1, 2 * sum(comb(a + b, i) for i in range(min(a, b) + 1)) / 2 ** (a + b))


def paired(data, mode):
    def ok(unit, m):
        return all(r.get(m, {}).get("success", False) for r in unit)

    pairs = Counter((ok(g, "chord"), ok(g, mode)) for g in groups(data))
    a, b = pairs[True, False], pairs[False, True]
    done = [r[mode] for r in data if "final" in r.get(mode, {})]
    return {
        "pass_draws": pairs[True, True] + b,
        "pass_bodies": sum(x["success"] for x in done),
        "gains": a,
        "losses": b,
        "complete": len(done),
        "reasons": Counter(
            r.get(mode, {}).get("reason", r.get("refusal", "missing")) for r in data
        ),
        "medians": {
            k: center([x[k] for x in done])
            for k in (
                "seconds",
                "final",
                "placement",
                "turn",
                "peak_drift",
                "stroke_error",
                "mass_error",
                "fraction_error",
            )
        },
        "cycles": sum(x["correct"] + x["route"] for x in done),
    }


def summary(data):
    out = {m: paired(data, m) for m in MODES}
    paths = [r["chord"]["shots"] for r in data if "final" in r.get("chord", {})]
    last = [p[-1] for p in paths]
    allshots = [s for p in paths for s in p]

    def err(s, k):
        z = complex(*s[k])
        return 1000 * abs(
            z - complex(*s["actual"]) if k in ("prior", "estimate") else z
        )

    a = out["beam"]
    out.update(
        bodies=len(data),
        units=len(groups(data)),
        structure=sum(
            r.get("parent") == r["parent_ref"] and r.get("site") == r["site_ref"]
            for r in data
        ),
        capture=sum(r.get("event") == r["event_ref"] for r in data),
        states=Counter(
            r["history"][-1]["state"] if r.get("history") else "early" for r in data
        ),
        scanned=sum(bool(r["reads"]) for r in data),
        pulse_count=sum(r["reads"] for r in data),
        shots=Counter(s["kind"] for s in allshots),
        fallbacks=Counter(s["fallback"] for s in allshots if "fallback" in s),
        last_mm={
            k: center([err(s, k) for s in last])
            for k in ("prior", "estimate", "actual", "after", "held")
        },
        closer=sum(err(s, "after") < err(s, "held") for s in last),
        rescued=sum(err(s, "after") <= 1 < err(s, "held") for s in last),
        harmed=sum(err(s, "held") <= 1 < err(s, "after") for s in last),
        faster=sum(
            r["chord"]["seconds"] < r["beam"]["seconds"]
            for r in data
            if "final" in r.get("chord", {}) and "final" in r.get("beam", {})
        ),
        slower=sum(
            r["chord"]["seconds"] > r["beam"]["seconds"]
            for r in data
            if "final" in r.get("chord", {}) and "final" in r.get("beam", {})
        ),
    )
    if data[0]["noise"] == 10 and len({r["layout"] for r in data}) == 3:
        out["primary_p"] = sign(a["gains"], a["losses"])
    return out


def report(data):
    return {
        str(n): {
            l: summary(
                [
                    r
                    for r in data
                    if r["noise"] == n and (l == "all" or r["layout"] == l)
                ]
            )
            for l in ("all", "far", "side", "any")
        }
        for n in (1, 10)
    }


if __name__ == "__main__":
    print(json.dumps(report(rows()), allow_nan=False, indent=2))
