"""Display recorded errors at 10 Hz, and exact two-world endpoint tradeoffs."""

import argparse
import json
from pathlib import Path

import numpy as np

from cove.report import groups

from .report import BASE, MODES, rows


def pack(r, path):
    data = {}
    with np.load(path / f"{r['seed']}-{r['layout']}-{r['kind']}.npz") as z:
        for mode in MODES:
            if mode not in z:
                continue
            x = z[mode][:, 1:].astype(float) - r["start"] - np.array(r["goal"])
            idx = np.unique(np.r_[np.arange(0, len(x), 40), len(x) - 1])
            data[mode] = (
                np.rint(1e6 * np.linalg.norm(x[idx], axis=1)).astype(int).tolist()
            )
    return data


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("folder", type=Path, nargs="?")
    args = cli.parse_args()
    data = groups(rows())
    tape = BASE / "frames.json"
    if args.folder:
        tape.write_text(
            json.dumps(
                [[pack(r, args.folder) for r in g] for g in data], separators=(",", ":")
            )
            + "\n"
        )
    page = (
        (BASE / "view.html")
        .read_text()
        .replace("/*DATA*/", json.dumps(data, separators=(",", ":")))
        .replace("/*TAPES*/", tape.read_text().strip())
    )
    (BASE.parent / "results" / "wake.html").write_text(page)
