"""Offline exhibit. Sample positions at the peak error in each 100 ms interval."""

import base64
import json
import sys

import numpy as np

from .report import MODES, ROOT, rows


def pack(data):
    assert np.max(abs(data)) < 32767
    return base64.b64encode(np.rint(data).astype("<i2").tobytes()).decode()


def extract(path):
    traces = []
    for r in rows():
        with np.load(path / f"{r['seed']}-{r['kind']}.npz", allow_pickle=False) as z:
            item = {}
            for k in MODES:
                if k not in r:
                    continue
                record = z[k].astype(float)
                xy = (record[:, 1:] - r["target"]) / r["radius"]
                error = np.linalg.norm(xy, axis=1)
                steps = np.arange(0, len(error), 40)
                idx = steps + np.argmax(
                    np.pad(error, (0, -len(error) % 40), constant_values=-1).reshape(
                        -1, 40
                    ),
                    axis=1,
                )
                item[k] = pack(
                    np.column_stack(
                        (xy[idx] * 100000, (record[idx, 0] - r["phi"]) * 10000)
                    )
                )
            if not item:
                item["survey"] = pack((z["survey"][::2, 0]) * 10000)
            traces.append(item)
    (ROOT / "frames.json").write_text(json.dumps(traces, separators=(",", ":")) + "\n")


def main():
    output = ROOT.parent / "results"
    output.mkdir(exist_ok=True)
    # Do not ship duplicate model coefficients inside the viewer.
    records = []
    for r in rows():
        row = {
            k: r[k]
            for k in (
                "kind",
                "seed",
                "n",
                "theta",
                "history",
                "state",
                "turn",
                "radius",
                "event",
                "target",
                "cargo_mass",
            )
        }
        for mode in MODES:
            if mode in r:
                row[mode] = {
                    k: r[mode][k]
                    for k in ("peak", "success", "angle", "reads", "ok", "seconds")
                }
        records.append(row)
    template = (ROOT / "viewer.html").read_text()
    (output / "moor.html").write_text(
        template.replace(
            "/*DATA*/", json.dumps(records, separators=(",", ":"))
        ).replace("/*TAPES*/", (ROOT / "frames.json").read_text().strip())
    )


if __name__ == "__main__":
    if len(sys.argv) > 1:
        from pathlib import Path

        extract(Path(sys.argv[1]))
    main()
