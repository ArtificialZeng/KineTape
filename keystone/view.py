"""Export matched 0.90 s trajectories, or rebuild the viewer from compact records."""

import argparse
import json
from pathlib import Path

import numpy as np

from .chord import REST
from .report import BASE, rows


def frames(folder, r):
    if "final" not in r.get("chord", {}):
        return []
    out = []
    with np.load(folder / f"{r['seed']}-{r['kind']}.npz", allow_pickle=False) as f:
        main = f["chord"]
        for item, passive in zip(r["chord"]["shots"], f["passive"], strict=True):
            j = item["tick"] - 1
            data = main[j : j + REST + 1]
            pair = np.column_stack((data[:, 1:], np.vstack([data[0], passive])[:, 1:]))
            delta = pair.astype(float) - np.tile(np.array(r["goal"]) + r["start"], 2)
            out.append(np.rint(delta[::5] * 1e6).astype(int).tolist())
    return out


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("folder", type=Path, nargs="?")
    args = cli.parse_args()
    tape = BASE / "frames.json"
    if args.folder:
        tape.write_text(
            json.dumps([frames(args.folder, r) for r in rows()], separators=(",", ":"))
            + "\n"
        )
    page = (
        (BASE / "view.html")
        .read_text()
        .replace("/*DATA*/", (BASE / "scores.json").read_text().strip())
        .replace("/*TAPES*/", tape.read_text().strip())
    )
    (BASE.parent / "results" / "keystone.html").write_text(page)
