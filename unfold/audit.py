"""Exploratory alternatives after opening the 72 outcomes."""

import json
from statistics import median

from .report import read


def assess(rows):
    r, m = zip(*rows, strict=True)
    queries = [q for x in m for q in x["queries"]]
    info = {
        "n": len(m),
        "visits": sum(x["stop"] == "visit" for x in r),
        "forced_outcome_changes": [
            x["seed"]
            for x in r
            if x["home"]["forced"]["ok"] != x["active"]["forced"]["ok"]
        ],
        "geometry": {
            "within": sum(x["passes"] for x in m),
            "queries": len(queries),
            "all12": sum(x["passes"] == 12 for x in m),
            "delivered_and_all12": sum(
                x["passes"] == 12 and y["active"]["pass"]
                for x, y in zip(m, r, strict=True)
            ),
            "median_mm": median(q[0] for q in queries),
            "median_deg": median(q[1] for q in queries),
            "types": sum(
                u == v for x in m for u, v in zip(x["actual"], x["kinds"], strict=True)
            ),
        },
    }
    for k in ("mass_pct", "gain_pct", "moments_pct"):
        info[k] = {"median": median(x[k] for x in m), "max": max(x[k] for x in m)}
    # The already chosen home command is frozen, so the choice of model is unchanged.
    for threshold in (1.0, 1.25, 1.5, 2.0):

        def accept(x, limit=threshold):
            return x["home"]["physical"] and x["home"]["risk"] <= limit

        info[str(threshold)] = {
            "send": sum(accept(x) for x in r),
            "pass": sum(
                accept(x) and x["home"]["forced"]["ok"] and x["pull"] is None for x in r
            ),
            "different": [x["seed"] for x in r if accept(x) != x["active"]["accepted"]],
        }
    return info


def audit():
    pairs = list(zip(read("duel"), read("models"), strict=True))
    assert all(x["seed"] == y["seed"] for x, y in pairs)
    return {
        key: assess([(x, y) for x, y in pairs if x["family"] == key])
        for key in ("aligned", "natural")
    }


if __name__ == "__main__":
    print(json.dumps(audit(), indent=2, allow_nan=False))
