"""Rebuild the offline endpoint explorer from extracted records or archived sensors."""

import argparse
import json
from pathlib import Path

from .report import HERE, TWINS


def extract(folder, rows):
    import numpy as np

    from plumb.rig import Machine

    from .rig import spins

    records = []
    for row in rows:
        seed, j = row["seed"], row["port"]
        sample = {}
        with np.load(folder / f"{seed}.npz", allow_pickle=False) as z:
            for key in TWINS:
                i = int(np.flatnonzero(z[key + "_law"][0] == j)[0])
                curves = [z[key + "_law"][1:, i].tolist()]
                if key + "_second" in z:
                    curves.append(z[key + "_second"][:, i].tolist())
                track = z[key + "_trace_" + str(j)]
                sample[key] = {
                    "curves": curves,
                    "trace": track[:, [0, 1, 2, 4, 5, 6, 8]].round(7).tolist(),
                }
                sample[key]["diagonal"] = float(z[key + "_diagonal_end"][j])
            if row["family"] == "three":
                r = Machine(seed, 6)
                w = r.W[spins(r)]
                speed = np.linalg.norm(w, axis=1)
                a, b, c = w / speed[:, None]
                offset = float((a @ b) * (b @ c))
                sample["polar"] = [
                    float(speed[1]),
                    offset,
                    float(a @ c - offset),
                    float(a @ np.cross(b, c)),
                ]
        records.append(sample)
    return records


def build():
    data = {
        n: json.loads((HERE / f"{n}.json").read_text())
        for n in ("scores", "report", "traces")
    }
    text = json.dumps(data, separators=(",", ":"), allow_nan=False).replace(
        "<", r"\u003c"
    )
    return (HERE / "template.html").read_text().replace("/*RECORDS*/", text)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--extract", type=Path)
    args = ap.parse_args()
    if args.extract:
        rows = json.loads((HERE / "scores.json").read_text())
        (HERE / "traces.json").write_text(
            json.dumps(extract(args.extract, rows), allow_nan=False) + "\n"
        )
    else:
        (HERE.parent / "results" / "odometer.html").write_text(build())
