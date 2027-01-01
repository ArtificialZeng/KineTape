"""Extract per-window readouts, then embed in a bilingual offline explorer."""

import argparse
import json

from .report import HERE, TWINS


def extract(folder, rows):
    import numpy as np

    data = []
    for r in rows:
        pair = {}
        with np.load(folder / f"{r['seed']}.npz", allow_pickle=False) as a:
            for key in TWINS:
                if key + "_ticks" not in a:
                    continue
                pair[key] = {
                    field: a[key + "_" + field].round(6).tolist()
                    for field in ("ticks", "plan", "truth", "d", "x", "stop", "sv")
                }
        data.append(pair)
    return data


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--extract", type=str)
    args = ap.parse_args()
    rows = json.loads((HERE / "scores.json").read_text())
    path = HERE / "traces.json"
    if args.extract:
        from pathlib import Path

        path.write_text(
            json.dumps(
                extract(Path(args.extract), rows),
                separators=(",", ":"),
                allow_nan=False,
            )
            + "\n"
        )
    else:
        html = (HERE / "template.html").read_text()
        small = []
        for r in rows:
            item = {
                k: r[k]
                for k in (
                    "seed",
                    "order",
                    "path",
                    "port",
                    "family",
                    "distance",
                    "nominal",
                    "ideal",
                )
            }
            item["lower"] = r.get("tube_lower")
            for k in TWINS:
                item[k] = {
                    name: r[k].get(name)
                    for name in (
                        "active",
                        "status",
                        "end",
                        "ticks",
                        "serial",
                        "swapped",
                        "error",
                    )
                }
            small.append(item)
        page = html.replace(
            "@@SCORES@@", json.dumps(small, separators=(",", ":"))
        ).replace("@@DATA@@", path.read_text().strip())
        (HERE.parent / "results" / "crossdrive.html").write_text(page)
