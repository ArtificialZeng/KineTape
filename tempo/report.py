"""Body-level outcomes. The repeated arms are paired, not independent replication."""

import json
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.stats import binomtest

HERE = Path(__file__).parent


def read(name):
    return json.loads((HERE / f"{name}.json").read_text())


def stats(v):
    return np.quantile(v, [0, 0.5, 0.9, 1]).tolist() if len(v) else []


def outcomes(rows):
    ok = sum(r["pass"] for r in rows)
    ci = binomtest(ok, len(rows)).proportion_ci()
    out = {"count": len(rows), "passed": ok, "interval": [ci.low, ci.high]}
    valid = [r for r in rows if "invalid" not in r]
    out.update(
        physical=sum(r["success"] for r in valid), invalid=len(rows) - len(valid)
    )
    for key in (
        "degrees",
        "closure",
        "rate",
        "steps",
        "reads",
        "seconds",
        "speed",
        "travel",
    ):
        out[key] = stats([r[key] for r in valid])
    return out


def report():
    cases, singles, audits = read("scores"), read("single"), read("modes")
    result = {"quantiles": [0, 0.5, 0.9, 1]}
    for name in cases[0]:
        if name in ("n", "seed"):
            continue
        out = result[name] = outcomes([r[name] for r in cases])
        rows = [r[name] for r in cases if "invalid" not in r[name]]
        for n in [4, 6, 8]:
            out[str(n)] = sum(r[name]["pass"] for r in cases if r["n"] == n)
        for key in ["false_discard", "false_rejection"]:
            out[key] = sum(len(r[key]) for r in rows)
        out["cuts"] = sum(
            r["n"] - len(r[name]["live"]) for r in cases if "live" in r[name]
        )
        out["interruptions"] = dict(
            Counter(i[3] for r in rows for i in r["interruptions"])
        )
        out["double_discard"] = sum(
            len(e.get("discard", [])) == 2 for r in rows for e in r["log"]["steps"]
        )
        intact = [x for r in rows for x in r["intact"]]
        out["intact"] = len(intact)
        out["discrepancy_over_limit"] = stats([x[0] / x[1] for x in intact])
        out["prediction_degrees"] = stats([x[2] for x in intact])
        if name in ("pairs", "scale"):
            wins = sum(r["late"]["pass"] and not r[name]["pass"] for r in cases)
            losses = sum(r[name]["pass"] and not r["late"]["pass"] for r in cases)
            out["paired"] = [
                wins,
                losses,
                binomtest(wins, wins + losses).pvalue if wins + losses else 1.0,
            ]
    result["all_four"] = sum(
        all(r[k]["pass"] for k in ("late", "cross", "clock", "clean")) for r in cases
    )
    out = result["single"] = outcomes(singles)
    for k in ("cycles", "passive_speed", "time_on", "goal_degrees"):
        out[k] = stats([r[k] for r in singles])
    out["turn_count"] = dict(Counter(str(len(r["log"]["plans"])) for r in singles))
    out["live_ports"] = dict(Counter(str(r["live"]) for r in singles))
    out["turn_lengths"] = dict(
        Counter(str(len(x["offsets"])) for r in singles for x in r["log"]["plans"])
    )
    out["locked_lower_bound_deg"] = stats(
        [np.rad2deg(r["required_tilt"]) for r in singles]
    )
    out["locked_unreachable"] = sum(
        r["required_tilt"] > float(np.deg2rad(0.25)) for r in singles
    )
    assert [r["seed"] for r in singles] == [r["seed"] for r in audits]
    result["modal_check"] = {
        k: stats([r[k] for r in audits]) for k in audits[0] if k != "seed"
    }
    return result


if __name__ == "__main__":
    print(json.dumps(report(), indent=2, allow_nan=False))
