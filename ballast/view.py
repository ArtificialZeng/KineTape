"""Offline 5 Hz projections for the two exchange experiments."""

import argparse
import json
from pathlib import Path

import numpy as np

from overlap.report import rows as other

from .report import BASE, rows


def tape(path, start, goal):
    z = path[:, 1:].astype(float) - start
    k = np.unique(np.r_[np.arange(0, len(z), 80), len(z) - 1])
    return np.rint(z[k] @ goal / np.linalg.norm(goal) * 1e5).astype(int).tolist()


def pairs(folder):
    shifts = json.loads((BASE / "shift.json").read_text())
    adapt = json.loads((BASE / "adapt.json").read_text())
    d = rows()
    for j, r in enumerate(d):
        if r["noise"] == 1:
            assert shifts[j]["seed"] == adapt[j]["seed"] == r["seed"]
            assert shifts[j]["layout"] == adapt[j]["layout"] == r["layout"]
            r.update(shift=shifts[j]["variants"], local=adapt[j])
    if folder:
        all_paths = []
        for r in d:
            p = f"{r['seed']}-{r['layout']}.npz"
            proj = {}
            with np.load(folder / p) as rec:
                for key in ("active", "off"):
                    proj[key] = [
                        tape(rec[key + str(j)], v["start"], r["goal"])
                        for j, v in enumerate(r["worlds"])
                    ]
            if r["noise"] == 1:
                start = r["worlds"][1 - r["source"]]["start"]
                with np.load(folder / ("shift-" + p)) as rec:
                    for key in rec.files:
                        proj[key] = [tape(rec[key], start, r["goal"])]
                with np.load(folder / ("adapt-" + p)) as rec:
                    proj["local"] = [tape(rec["path"], start, r["goal"])]
            all_paths.append(proj)
        save(BASE, all_paths)
    return d


def single(folder):
    d = other()
    if folder:
        paths = []
        for r in d:
            p = f"{r['seed']}-{r['layout']}-{r['kind']}.npz"
            with np.load(folder / p) as z:
                paths.append(
                    {
                        "active": [tape(z["path"], r["start"], r["goal"])]
                        if "path" in z
                        else []
                    }
                )
        save(BASE.parent / "overlap", paths)
    return d


def save(folder, data):
    (folder / "frames.json").write_text(json.dumps(data, separators=(",", ":")) + "\n")


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("--ballast", type=Path)
    cli.add_argument("--overlap", type=Path)
    args = cli.parse_args()
    for name, records in [
        ("ballast", pairs(args.ballast)),
        ("overlap", single(args.overlap)),
    ]:
        page = (BASE / "view.html").read_text().replace("/*NAME*/", name)
        page = page.replace("/*DATA*/", json.dumps(records, separators=(",", ":")))
        page = page.replace(
            "/*TAPES*/", (BASE.parent / name / "frames.json").read_text().strip()
        )
        (BASE.parent / "results" / (name + ".html")).write_text(page)
