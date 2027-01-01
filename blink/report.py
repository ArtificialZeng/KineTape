"""Aggregate the frozen body-level endpoints and fixed-order paired contrasts."""

import json
from pathlib import Path

import numpy as np
from scipy.stats import binomtest

HERE = Path(__file__).parent


def summarize(rows):
    result = {}
    for name in rows[0]:
        if name in ("seed", "target"):
            continue
        trials = [r[name] for r in rows]
        valid = [r for r in trials if "invalid" not in r]
        ok = sum(r["success"] for r in trials)
        ci = binomtest(ok, len(rows)).proportion_ci()
        s = {
            "bodies": len(rows),
            "valid": len(valid),
            "success": ok,
            "low": ci.low,
            "high": ci.high,
        }
        for k in valid[0] if valid else []:
            if k in ["success", "nodes"]:
                continue
            v = [r[k] for r in valid]
            s[k] = np.quantile(v, [0, 0.5, 0.9, 1]).tolist()
        s["four_active"] = sum(r["midpulse"] == 4 for r in valid)
        s["exact_reads"] = {
            str(k): sum(r["learn"] + r["check"] == k for r in valid) for k in range(11)
        }
        if name in ("ignore", "single"):
            wins = sum(r["four"]["success"] and not r[name]["success"] for r in rows)
            losses = sum(not r["four"]["success"] and r[name]["success"] for r in rows)
            s["paired"] = {
                "wins": wins,
                "losses": losses,
                "p": binomtest(wins, wins + losses).pvalue if wins + losses else 1.0,
            }
        result[name] = s
    return result


if __name__ == "__main__":
    print(
        json.dumps(
            summarize(json.loads((HERE / "scores.json").read_text())),
            indent=2,
            allow_nan=False,
        )
    )
