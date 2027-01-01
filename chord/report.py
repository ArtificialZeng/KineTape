"""Summaries from individual records, with no new simulations."""

import json
from collections import Counter
from pathlib import Path
from statistics import median

import numpy as np
from scipy.stats import binomtest

HERE = Path(__file__).parent


def stats(x):
    return np.quantile(x, [0.5, 0.9, 1]).tolist() if len(x) else None


def count(rows, arm, other=None):
    w = [bool(r.get(arm, {}).get("success")) for r in rows]
    if other:
        rhs = [bool(r.get(other, {}).get("success")) for r in rows]
        a = sum(x and not y for x, y in zip(w, rhs, strict=True))
        b = sum(y and not x for x, y in zip(w, rhs, strict=True))
        return {"win": a, "loss": b, "p": binomtest(a, a + b).pvalue if a + b else 1.0}
    interval = binomtest(sum(w), len(w)).proportion_ci()
    return {"n": len(w), "hits": sum(w), "ci": [interval.low, interval.high]}


def outage(rows):
    models = [r["model"] for r in rows if "model" in r]
    out = {
        "models": len(models),
        "trees": sum(m["tree"] for m in models),
        "positive": sum(m["positive"] for m in models),
        "relative": stats([m["metric_relative"] for m in models]),
        "shape": stats([m["shape_relative"] for m in models]),
        "drive_medians": np.median(
            [m["drive_relative"] for m in models], axis=0
        ).tolist(),
    }
    for arm in ("full", "powered", "linear"):
        ok = [r[arm] for r in rows if "deg" in r.get(arm, {})]
        data = count(rows, arm)
        data.update(
            planned=len(ok),
            confident=sum(t["confident"] for t in ok),
            false=sum(t["confident"] and not t["success"] for t in ok),
            missed=sum(t["success"] and not t["confident"] for t in ok),
        )
        for key in ("deg", "pred_deg", "base_mm", "q_peak", "motion", "calls"):
            data[key] = stats([t[key] for t in ok])
        if arm == "full":
            pairs = [t for t in ok if t["unedited_deg"] is not None]
            data["same_tape"] = {
                "n": len(pairs),
                "unedited_deg": stats([t["unedited_deg"] for t in pairs]),
                "lower": sum(t["pred_deg"] < t["unedited_deg"] for t in pairs),
            }
        else:
            data["full_vs_arm"] = count(rows, "full", arm)
        out[arm] = data
    return out


def cargo(rows):
    out = {}
    for arm in ("world", "local", "random"):
        valid = [v[arm] for v in rows if arm in v]
        d = count(rows, arm)
        d.update(
            states=dict(Counter(v["state"] for v in valid)),
            false=sum(v["state"] == "stop" and not v["success"] for v in valid),
            ticks=median(v["ticks"] for v in valid),
            travel_mm=median(v["travel"] for v in valid),
        )
        if arm != "world":
            d["world_vs_arm"] = count(rows, "world", arm)
        else:
            for k in [0, 1]:
                z = [
                    r["trace"][k]
                    for r in valid
                    if len(r["trace"]) > k and "end_mm" in r["trace"][k]
                ]
                d[f"forecast_{k + 1}"] = {
                    "n": len(z),
                    "end_mm": stats([t["end_mm"] for t in z]),
                    "rms_mm": stats([t["rms_mm"] for t in z]),
                }
        out[arm] = d
    return out


def summary():
    rows = json.loads((HERE / "scores.json").read_text())
    delivery = json.loads((HERE / "delivery.json").read_text())
    out = {"single": outage([r for r in rows if r["group"] != "double"])}
    for name in ["serial", "tree", "double"]:
        out[name] = outage([r for r in rows if r["group"] == name])
    out["delivery"] = cargo(delivery)
    return out


if __name__ == "__main__":
    print(json.dumps(summary(), allow_nan=False, indent=2))
