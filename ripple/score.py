"""Report mechanical identification, decisions and execution separately."""

import json
import sys
from pathlib import Path
from statistics import median

import numpy as np

from bough.score import relation
from bough.score import score as tasks

ROOT = Path(__file__).resolve().parent


def load(folder=ROOT / "data"):
    return [json.loads(f.read_text()) for f in sorted(Path(folder).glob("*.json"))]


def summary(data):
    s = tasks(data)
    for k in ("direct", "ancestors", "false_ancestor", "missing_ancestor"):
        # D only stores tie breaks and path-to-off-path edges in this experiment.
        del s[k]
        for r in s["results"]:
            r.pop(k, None)
    stats = {}
    extra = {}
    for d, r in zip(data, s["results"], strict=True):
        if "seconds" in d:
            r.update(
                initial_order=d["reach"][-1]["order"] == d["path"],
                closer=d["reach"][-1]["miss"] < d["initial"],
                seconds=d["seconds"],
                switch=d["reach"][-1]["switch"],
                last_mm=1000 * d["reach"][-1]["miss"],
            )
        if "gain_truth" in d:
            diff = abs(np.array(d["gain_fit"]) - d["gain_truth"]) / d["gain_truth"]
            r.update(
                worst_gain_fraction=float(max(diff)),
                model_rms=d["model_rms"],
                total_id_seconds=d["seconds"]
                + [0.96, 1.6, 2.56][len(d["attempts"]) - 1],
            )
        if "estimate" in d:
            r.update(mass_g=1000 * abs(d["mass"] - d["estimate"]))
        if "versions" not in d:
            continue
        t = relation(d["truth"])
        paths = d["path"]
        off = np.setdiff1d(np.arange(d["n"]), paths)
        correct = t[np.ix_(paths, off)].sum(0)
        r["depth_truth"] = correct.tolist()
        for k, v in [
            ("ripple", d),
            ("pooled", {"depth": d["versions"][0]}),
            ("slow", d.get("slow", {})),
            ("plain", d.get("plain", {})),
        ]:
            group = extra.setdefault(k, {"depth": 0, "mask": 0})
            z = r[k] = {}
            if "depth" in v:
                z["depth"] = r["order"] and np.array_equal(v["depth"], correct)
                group["depth"] += int(z["depth"])
                if "k" in d:
                    z["mask"] = r["order"] and np.array_equal(
                        np.array(v["depth"]) <= d["k"], correct <= d["k"]
                    )
                    group["mask"] += int(z["mask"])
            if "parents" in v:
                z["tree"] = v["parents"] == d["truth"]
                group["tree"] = group.get("tree", 0) + int(z["tree"])
    for key in (
        "seconds",
        "total_id_seconds",
        "last_mm",
        "worst_gain_fraction",
        "mass_g",
        "model_rms",
    ):
        v = [r[key] for r in s["results"] if key in r]
        if v:
            stats[key] = {"n": len(v), "median": median(v), "max": max(v)}
    for k, v in (
        ("ripple", data),
        ("slow", [d.get("slow", {}) for d in data]),
        ("plain", [d.get("plain", {}) for d in data]),
    ):
        a = [d["rms_u"] for d in v if "rms_u" in d]
        if a:
            extra.setdefault(k, {})["median_effort_rms"] = median(a)
            extra[k]["effort_n"] = len(a)
    return {
        "identification": extra,
        "statistics": stats,
        "initial_order": sum(r.get("initial_order", False) for r in s["results"]),
        "switch": sum(r.get("switch", False) for r in s["results"]),
        "closer": sum(r.get("closer", False) for r in s["results"]),
        **s,
    }


if __name__ == "__main__":
    print(json.dumps(summary(load(*sys.argv[1:])), indent=2, allow_nan=False))
