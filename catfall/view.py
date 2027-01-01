"""Assemble a bilingual offline viewer from the decision table and compact traces."""

import base64
import json
import sys
from pathlib import Path

import numpy as np

from .report import rows

ROOT = Path(__file__).resolve().parent


def pack(positions):
    # Int16 milliradian fractions for the display only. Raw tapes stay unchanged.
    assert np.max(abs(positions)) < 3.2767
    return base64.b64encode(np.rint(positions * 10000).astype("<i2").tobytes()).decode()


def extract(path):
    traces = []
    for r in rows():
        with np.load(path / f"{r['seed']}.npz", allow_pickle=False) as z:
            item = {}
            for k in ("idle", "null"):
                if k not in r:
                    continue
                # Ten display frames per second. Each excursion value is the
                # maximum over its interval. The final interval may be shorter.
                trace = z[k + "_trace"]
                item[k] = pack(z[k + "_pose"][::2])
                item[k + "_peak"] = (
                    np.rint(
                        np.maximum.reduceat(trace[:, 1], np.arange(0, len(trace), 40))
                        * 1e6
                    )
                    .astype(int)
                    .tolist()
                )
            if "idle" not in r:
                item["survey"] = pack(z["actual"][::2])
            if "idle_coast" in z:
                item["coast"] = (
                    np.rint(z["idle_coast"][::40] * 100000).astype(int).tolist()
                )
        traces.append(item)
    (ROOT / "frames.json").write_text(json.dumps(traces, separators=(",", ":")) + "\n")


def main():
    template = (ROOT / "viewer.html").read_text()
    results = ROOT.parent / "results"
    results.mkdir(exist_ok=True)
    records = json.dumps(rows(), separators=(",", ":"), allow_nan=False)
    (results / "catfall.html").write_text(
        template.replace("/*DATA*/", records).replace(
            "/*TAPES*/", (ROOT / "frames.json").read_text().strip()
        )
    )


if __name__ == "__main__":
    if len(sys.argv) > 1:
        extract(Path(sys.argv[1]))
    main()
