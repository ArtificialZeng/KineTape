"""Rebuild the 88-record interactive display from sensor traces or the released summary."""

import argparse
import json
from pathlib import Path

from .report import HERE


def extract(folder, rows):
    import numpy as np

    data = []
    for r in rows:
        with np.load(folder / (r["name"] + ".npz"), allow_pickle=False) as z:

            def windows(x):
                v = x.reshape(59, 30, -1)
                return np.sqrt(np.mean(v**2, axis=(1, 2))).round(10).tolist()

            def gap(name):
                delta = z[name] - z["a"][:1770]
                return [windows(delta[:, i]) for i in range(2)]

            data.append(
                {
                    "active": gap("b"),
                    "passive": gap("passive_b"),
                    "extra": windows(z["v"] - z["passive_v"]),
                }
            )
    return data


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--extract", type=Path)
    args = ap.parse_args()
    rows = json.loads((HERE / "scores.json").read_text())
    path = HERE / "traces.json"
    if args.extract:
        path.write_text(
            json.dumps(
                extract(args.extract, rows), separators=(",", ":"), allow_nan=False
            )
            + "\n"
        )
    else:
        html = (HERE / "template.html").read_text()
        html = (
            html.replace("@@SCORES@@", json.dumps(rows, separators=(",", ":")))
            .replace("@@DATA@@", path.read_text().strip())
            .replace("@@REPORT@@", (HERE / "report.json").read_text())
        )
        (HERE.parent / "results" / "echo.html").write_text(html)
