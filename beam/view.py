"""Compact trajectory traces and switches for the bilingual offline viewer."""

import argparse
import base64
import json
from pathlib import Path

import numpy as np

from cove.report import groups

from .report import BASE, MODES, rows


def pack(path, r):
    g = complex(*r["goal"])
    s = (
        (path[:, 1].astype(float) + 1j * path[:, 2] - complex(*r["start"]))
        * g.conjugate()
        * 1000
        / abs(g)
    )
    z = np.rint(np.column_stack((s.real, s.imag)) * 100)
    assert abs(z).max() < 32768
    return base64.b64encode(z.astype("<i2").tobytes()).decode()


def collect(root):
    samples = []
    for unit in groups(rows()):
        pair = []
        for r in unit:
            out = {}
            with np.load(
                root / f"{r['seed']}-{r['kind']}.npz", allow_pickle=False
            ) as z:
                for m in ("task", "fine", "dense", "stationary"):
                    if m not in z:
                        continue
                    start = z["early"][-1:]
                    cutoff = r[m].get("scan_ticks")
                    if cutoff:
                        out[m] = pack(np.vstack((start, z[m][3:cutoff:4])), r)
                    else:
                        out[m] = pack(np.vstack((start, z[m][39::40])), r)
            pair.append(out)
        samples.append(pair)
    (BASE / "frames.json").write_text(json.dumps(samples, separators=(",", ":")) + "\n")


def render():
    data = []
    for unit in groups(rows()):
        pair = []
        for r in unit:
            item = {
                k: r[k]
                for k in (
                    "seed",
                    "kind",
                    "layout",
                    "noise",
                    "theta",
                    "prefix",
                    "n",
                    "decision",
                    "fixed",
                )
                if k in r
            }
            item["exit"] = r["history"][-1]["state"] if r.get("history") else "refuse"
            for m in MODES:
                if m in r:
                    item[m] = {
                        k: r[m][k]
                        for k in (
                            "reason",
                            "success",
                            "pulses",
                            "reads",
                            "at_stop",
                            "final",
                            "tube",
                            "stop",
                            "scan_ticks",
                            "tol",
                            "feasible",
                            "covers",
                            "lo",
                            "hi",
                        )
                        if k in r[m]
                    }
            pair.append(item)
        data.append(pair)
    html = (
        (BASE / "viewer.html")
        .read_text()
        .replace("/*DATA*/", json.dumps(data, separators=(",", ":")))
        .replace("/*TAPES*/", (BASE / "frames.json").read_text().strip())
    )
    (BASE.parent / "results" / "beam.html").write_text(html)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("--records", type=Path)
    args = cli.parse_args()
    if args.records:
        collect(args.records)
    render()
