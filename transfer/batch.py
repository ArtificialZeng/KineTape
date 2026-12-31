"""Prospective comparison. Equal commanded strokes, clocks, marginal schedules."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from carried.batch import safe

from .motion import offsets, roles
from .trial import trial


def case(seed):
    L = 9 if seed < 73024 else 12
    runs = {}
    traces = {}
    cache = {}
    for method in ("coded", "aligned", "shuffled"):
        timing = offsets(L, seed + 970 if method == "shuffled" else method)
        key = tuple(timing)
        if key in cache:
            source = cache[key]
            r = runs[source]
            runs[method] = dict(
                **{k: v for k, v in r.items() if k not in ("schedule", "outcomes")},
                schedule=method,
                reused=source,
                outcomes={"fit": r["outcomes"]["fit"]},
            )
            continue
        cache[key] = method
        record = seed == 73000 and method != "shuffled"
        r, d = trial(seed, L, method, record)
        x = r["exchange"]
        x["pass"] = bool(
            safe(x)
            and x["contaminated"] == 0
            and x["terminal_incoming"] == int(roles(L).sum())
            and x["terminal_old"] == 0
        )
        for m in r["outcomes"].values():
            m["delivery_pass"] = bool(safe(m) and all(m["matches"]))
            m["full_pass"] = x["pass"] and m["delivery_pass"]
        r["offsets"] = timing.tolist()
        r["ideal_hidden_pairs"] = int(
            L * sum(timing[j] == timing[j + 1] for j in range(1, L - 1, 2))
        )
        runs[method] = r
        if record:
            traces.update({method + "_" + k: v for k, v in d.items()})
    return runs, traces


def summarize(rows):
    out = {}
    for name in ("coded", "aligned", "shuffled", "old", "exact"):
        r = [u[name if name in u else "coded"] for u in rows]
        e = [u["exchange"] for u in r]
        a = [u["outcomes"].get(name, u["outcomes"]["fit"]) for u in r]
        stats = {
            "exchanges": sum(m["pass"] for m in e),
            "passed": sum(m["full_pass"] for m in a),
            "passed_by_size": [
                sum(m["full_pass"] for m in g) for g in [a[:24], a[24:]]
            ],
            "delivery_pass": sum(m["delivery_pass"] for m in a),
            "reused": sum("reused" in u for u in r),
            "uncontaminated": sum(not v["contaminated"] for v in e),
        }
        for prefix, g, keys in [
            (
                "exchange_",
                e,
                [
                    "height_mm",
                    "tilt_deg",
                    "min_normal_N",
                    "positive_work_J",
                    "net_work_J",
                    "actual_path_m",
                    "peak_command",
                ],
            ),
            (
                "delivery_",
                a,
                [
                    "height_mm",
                    "tilt_deg",
                    "peak_command",
                    "min_normal_N",
                    "link_rmse",
                    "paired_edge_rmse",
                ],
            ),
        ]:
            for k in keys:
                stats[prefix + k] = dict(
                    zip(
                        ("min", "median", "max"),
                        np.percentile([m[k] for m in g], [0, 50, 100]),
                    )
                )
        out[name] = stats
    for field in ("positive_work_J", "actual_path_m", "peak_command"):
        out[field + "_paired_ratio_median"] = {
            n: np.median(
                [u["coded"]["exchange"][field] / u[n]["exchange"][field] for u in rows]
            )
            for n in ("aligned", "shuffled")
        }
    return out


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(exist_ok=True, parents=True)
    results = []
    with ProcessPoolExecutor(5) as pool:
        for r, t in pool.map(case, range(73000, 73048)):
            if t:
                np.savez_compressed(dest / "first.npz", **t)
            results.append(r)
            print(
                r["coded"]["seed"],
                [
                    (k, v["exchange"]["pass"], v["outcomes"]["fit"]["full_pass"])
                    for k, v in r.items()
                ],
                flush=True,
            )
            (dest / "cases.json").write_text(json.dumps(results, indent=2) + "\n")
    (dest / "summary.json").write_text(json.dumps(summarize(results), indent=2) + "\n")
