"""Compile a bilingual offline exhibit from decimated primary motion and full scores."""

import base64
import json
import sys
from pathlib import Path

import numpy as np

from .report import MODES, ROOT, rows


def extract(directory):
    tapes = []
    for r in rows():
        file = directory / f"{r['seed']}-{r['kind']}-{r['layout']}.npz"
        with np.load(file, allow_pickle=False) as z:
            if "motion" not in z:
                tapes.append("")
                continue
            p = np.column_stack([z["motion"][::4], z["actual"][::4, 1:]])
            codes = np.rint(p * 10000)
            assert abs(codes).max() < 32767
            tapes.append(base64.b64encode(codes.astype("<i2").tobytes()).decode())
    (ROOT / "frames.json").write_text(json.dumps(tapes, separators=(",", ":")) + "\n")


def main():
    result = ROOT.parent / "results"
    result.mkdir(exist_ok=True)
    scores = []
    for r in rows():
        v = {
            k: r[k]
            for k in (
                "seed",
                "kind",
                "layout",
                "state",
                "site",
                "n",
                "parent",
                "theta",
                "offset",
                "v",
                "delta",
                "goal",
                "start",
                "turn",
                "noise",
                "event",
                "history",
                "fit_site",
                "fit_parent",
                "hypothetical_lower",
            )
            if k in r
        }
        for m in MODES:
            if m in r:
                v[m] = {
                    k: r[m][k]
                    for k in (
                        "success",
                        "distance",
                        "theta",
                        "placement",
                        "turn",
                        "gain",
                        "queries",
                        "status",
                        "seconds",
                    )
                    if k in r[m]
                }
        scores.append(v)
    contents = (
        (ROOT / "viewer.html")
        .read_text()
        .replace("/*DATA*/", json.dumps(scores, separators=(",", ":")))
        .replace("/*TAPES*/", (ROOT / "frames.json").read_text().strip())
    )
    (result / "sounding.html").write_text(contents)


if __name__ == "__main__":
    if len(sys.argv) > 1:
        extract(Path(sys.argv[1]))
    main()
