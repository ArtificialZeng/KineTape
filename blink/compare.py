"""Counts including failures for the held-out correction study."""

import json
from pathlib import Path

import numpy as np
from scipy.stats import binomtest

HERE = Path(__file__).parent


def passed(r, name):
    return (
        r.get("pass_before", False)
        if name == "before"
        else r.get(name, {}).get("success", False)
    )


def stats(xs):
    return np.quantile(xs, [0.5, 0.9, 1]).tolist() if xs else None


def summarize(rows):
    obj = {}
    for k in ("noisy", "unequal", "mixed", "irregular"):
        cases = [row[k] for row in rows if k in row]
        ok = [r for r in cases if "invalid" not in r]
        s = {
            "n": len(cases),
            "valid": len(ok),
            "four_active": sum(r["midpulse"] == 4 for r in ok),
            "read": sum("observed" in r for r in ok),
            "before": sum(passed(r, "before") for r in cases),
            "before_err": stats([r["before"] for r in ok]),
        }
        for tag in ("short", "long"):
            z = [r[tag] for r in ok]
            s[tag] = {
                "success": sum(passed(r, tag) for r in cases),
                "acted": sum(r["extra"] > 0 for r in z),
            }
            for v in ("degrees", "extra", "effort", "closure", "rate"):
                s[tag][v] = stats([r[v] for r in z])
        obj[k] = s
    fresh = [r for r in rows if "irregular" in r]
    hit = {
        t: np.array(
            [all(passed(r[k], t) for k in ("mixed", "irregular")) for r in fresh]
        )
        for t in ("before", "short", "long")
    }
    obj["paired"] = {"n": len(fresh), "short": int(hit["short"].sum())}
    for t in ("long", "before"):
        w = int(sum(hit["short"] & ~hit[t]))
        l = int(sum(~hit["short"] & hit[t]))
        obj["paired"][t] = {
            "success": int(sum(hit[t])),
            "wins": w,
            "losses": l,
            "p": binomtest(w, w + l).pvalue if w + l else 1.0,
        }
    return obj


if __name__ == "__main__":
    print(
        json.dumps(
            summarize(json.loads((HERE / "extra.json").read_text())),
            indent=2,
            allow_nan=False,
        )
    )
