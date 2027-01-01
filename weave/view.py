"""Offline comparison from saved trajectories and diagnostics."""

import json
import sys
from pathlib import Path

import numpy as np


def read(file):
    return json.loads(Path("weave", file + ".json").read_text())


def time_slice(directory):
    points = {}
    for r in read("grips"):
        if "chosen" not in r:
            continue
        with np.load(directory / f"grip-{r['seed']}.npz", allow_pickle=False) as data:
            points[str(r["seed"])] = {
                k: float(
                    np.linalg.norm(data[r[k]["record"] + "_truth"][90] - r["goal"])
                )
                for k in ("one", "tip", "base", "chosen")
            }
    Path("weave/at910.json").write_text(
        json.dumps(points, separators=(",", ":")) + "\n"
    )


def build():
    records = read("grips") + read("scores")
    points = read("at910")
    data = []
    for r in records:
        g = ["grip", "primary", "noise", "fixed", "nine", "serial"].index(
            r.get("group", "grip")
        )
        row = {k: r.get(k) for k in ("seed", "theta", "parent", "predicted", "path")}
        row["batch"] = g
        for name in ("tip", "one", "base", "chosen", "early", "late"):
            if name not in r:
                continue
            x = r[name]
            arm = {
                k: x.get(k)
                for k in ("status", "time", "error", "path", "mount", "record")
            }
            h = x["history"][1]
            arm["history"] = [None, h]
            arm["early_error"] = x["early_error"] if g else points[str(r["seed"])][name]
            arm["prefix"] = (
                h[2] == (r["path"] if g else x["path"])
                and abs(h[1] - r["theta"]) <= 0.01
                and (bool(g) or (h[4] > 1.0e-5 and h[3] < 8.0e-6))
            )
            arm["curve"] = [
                20,
                *np.round(
                    1000 * np.linalg.norm(np.subtract(x["trail"], r["goal"]), axis=1), 4
                ).tolist(),
            ]
            row[name] = arm
        data.append(row)
    page = Path("weave/page.html").read_text()
    return page.replace(
        "__DATA__", json.dumps(data, separators=(",", ":"), allow_nan=False)
    )


if __name__ == "__main__":
    if len(sys.argv) > 1:
        time_slice(Path(sys.argv[1]))
    Path("results/weave.html").write_text(build())
