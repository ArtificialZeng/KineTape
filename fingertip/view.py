"""Embed only observed frames and computed lines. Hide truth unless requested."""

import json
import sys
from pathlib import Path

import numpy as np

from .report import METHODS, ROOT, load, success


def data(folder):
    records = []
    for r in load():
        result = {
            key: r[key] for key in ("seed", "source", "truth", "mass", "axes", "origin")
        }
        for k in METHODS:
            d = r[k]
            f = folder / f"{r['seed']}-{k}.npz"
            if k == "matched" and not f.exists() and r["active"] == d:
                result[k] = "active"
                continue
            with np.load(f) as packet:
                q = packet["q"][::40]
                tip = packet["tip"]
                assert len(q) == len(tip)
            info = {
                key: d[key]
                for key in (
                    "home",
                    "w",
                    "v",
                    "attempts",
                    "seconds",
                    "estimate",
                    "angular_error",
                )
            }
            info.update(
                passed=success(r, k),
                refused=d.get("abstain", False),
                error=d.get("error"),
                q=q.round(6).tolist(),
                tip=tip.round(6).tolist(),
            )
            result[k] = info
        records.append(result)
    return records


if __name__ == "__main__":
    tpl = (ROOT / "template.html").read_text()
    packed = json.dumps(data(Path(sys.argv[1])), separators=(",", ":"))
    (ROOT.parent / "results" / "fingertip.html").write_text(
        tpl.replace("/*DATA*/", packed)
    )
