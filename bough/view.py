"""Offline bilingual graph and synchronized cargo trace viewer."""

import json

import numpy as np

from .score import ROOT, load


def encode(d):
    r = {
        k: d[k]
        for k in (
            "seed",
            "path",
            "truth",
            "order",
            "parents",
            "sufficient",
            "active",
            "off",
            "depth",
            "impact",
            "source",
            "use",
            "ports",
        )
    }
    r["branches"] = {}
    for k, b in d["branches"].items():
        z = {j: b.get(j) for j in ("mask", "error", "failure")}
        if "trace" in b:
            trace = np.asarray(b["trace"])
            z["cargo"] = (
                ((trace[:, 4:6] - d["destination"][:2]) * 1000).round(3).tolist()
            )
        r["branches"][k] = z
    return r


if __name__ == "__main__":
    rows = json.dumps(
        [encode(d) for d in load()], separators=(",", ":"), allow_nan=False
    )
    (ROOT.parent / "results" / "bough.html").write_text(
        (ROOT / "template.html").read_text().replace("/*ROWS*/", rows)
    )
