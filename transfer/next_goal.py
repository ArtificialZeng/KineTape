"""Fresh paired comparison of three information requirements at planning time."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from carried.batch import safe
from relay.experiment import build

from .motion import roles
from .planner import choices, plan
from .trial import trial


def case(seed):
    L = 9 if seed < 74024 else 12
    _, _, old, loads, _ = build(seed, L)
    target = loads[0] > 0
    table = choices(old, target)
    out = {}
    cache = {}
    for arm in ["full", "goal", "cost_only"]:
        p, predicted = plan(L, table, arm)
        if p in cache:
            source = cache[p]
            out[arm] = dict(out[source], reused=source)
            continue
        cache[p] = arm
        run, _ = trial(seed, L, p)
        s = run["exchange"]
        d = run["outcomes"]["fit"]
        ok = bool(
            safe(s)
            and safe(d)
            and all(d["matches"])
            and not s["contaminated"]
            and s["terminal_incoming"] == int(roles(L).sum())
            and not s["terminal_old"]
        )
        tied = [
            (u, v)
            for u, v in zip(*np.nonzero(np.triu(old < 0, 1)))
            if u // L == v // L and roles(L)[u] == roles(L)[v] and p[u % L] == p[v % L]
        ]
        risk = [int(sum(bool(a[u]) != bool(a[v]) for u, v in tied)) for a in loads]
        out[arm] = {
            "seed": seed,
            "L": L,
            "offsets": p,
            "selected": run["selected"],
            "predicted_J": predicted,
            "exchange": s,
            "delivery": d,
            "passed": ok,
            "tied_links": len(tied),
            "tied_split_current_and_alternates": risk,
        }
    return out


def summarize(cases):
    stats = {}
    for arm in ("full", "goal", "cost_only"):
        a = [r[arm] for r in cases]
        stats[arm] = {
            "passed": sum(x["passed"] for x in a),
            "reused": sum("reused" in x for x in a),
            "partially_unidentified": sum(x["tied_links"] > 0 for x in a),
            "unidentified_links": sum(x["tied_links"] for x in a),
            "risk_now": sum(x["tied_split_current_and_alternates"][0] > 0 for x in a),
            "risk_other": sum(
                n > 0 for x in a for n in x["tied_split_current_and_alternates"][1:]
            ),
            "link_rmse_median": np.median([x["delivery"]["link_rmse"] for x in a]),
            "height_median": np.median([x["delivery"]["height_mm"] for x in a]),
            "height_max": max(x["delivery"]["height_mm"] for x in a),
            "positive_J": sum(x["exchange"]["positive_work_J"] for x in a),
        }
    f = np.array([r["full"]["exchange"]["positive_work_J"] for r in cases])
    g = np.array([r["goal"]["exchange"]["positive_work_J"] for r in cases])
    stats["goal_vs_full"] = {
        "lower": int(sum(g < f)),
        "same": int(sum(g == f)),
        "higher": int(sum(g > f)),
        "median_reduction": np.median(1 - g / f),
        "aggregate_reduction": 1 - g.sum() / f.sum(),
    }
    return stats


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(parents=True, exist_ok=True)
    cases = []
    with ProcessPoolExecutor(5) as pool:
        for case_data in pool.map(case, range(74000, 74048)):
            cases.append(case_data)
            print(
                case_data["goal"]["seed"],
                case_data["goal"]["passed"],
                case_data["goal"]["tied_links"],
                flush=True,
            )
            (dest / "goals.json").write_text(json.dumps(cases, indent=2) + "\n")
    (dest / "goal_summary.json").write_text(
        json.dumps(summarize(cases), indent=2) + "\n"
    )
