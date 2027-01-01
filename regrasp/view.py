"""Distil the measured traces into a bilingual, network-free viewer."""

import argparse
import json
from pathlib import Path

import numpy as np

from .report import BASE, rows
from .world import desired


def series(z, step):
    idx = np.unique(np.r_[np.arange(0, len(z), step), len(z) - 1])
    return np.rint(z[idx] * 1.0e6).astype(int).tolist()


def build(primary, extra):
    data = rows()
    forecasts = iter(json.loads((BASE / "forecast.json").read_text()))
    out = []
    for r in data:
        entry = {
            k: r[k]
            for k in (
                "group",
                "seed",
                "kind",
                "layout",
                "n",
                "theta",
                "score",
                "seconds",
                "exchange",
                "parent_ref",
                "other_ref",
            )
        }
        p = r["policy"]
        entry["policy"] = {
            k: p[k]
            for k in (
                "choice",
                "h",
                "parent",
                "other",
                "commit",
                "transfer",
                "risk",
                "mass",
            )
            if k in p
        }
        name = "{group}-{seed}-{layout}-{kind}.npz".format(**r)
        with np.load(primary / name) as f:
            if "start" in r:
                pos = f["path"][:, 1:].astype(float) - r["start"]
                g = np.asarray(r["goal"])
                entry["trace"] = series(pos @ g / np.linalg.norm(g), 40)
                entry["length"] = round(np.linalg.norm(g) * 1e6)
                entry["at"] = r["event_ref"]
            if "unseen" in r:
                entry["unseen"] = r["unseen"]
                target = desired(complex(*r["challenge"]))
                for item in entry["unseen"]:
                    curves = {}
                    for mode in ("active", "pose", "original", "fixed"):
                        if mode in item:
                            a = f[mode + "_" + str(item["site"])]
                            curves[mode] = series(
                                abs(a[:, 1] + 1j * a[:, 2] - target), 3
                            )
                    item["curves"] = curves
        if r["group"] in ("regular", "stress"):
            a = next(forecasts)
            assert all(a[k] == r[k] for k in ("group", "seed", "layout", "kind"))
            entry["f"] = a
            if "predicted" in a:
                with np.load(extra / ("forecast-" + name)) as f:
                    a["curves"] = {
                        k: series(
                            np.linalg.norm(f[k][:, :2] - f["actual"][:, :2], axis=1), 5
                        )
                        for k in ("predicted", "unchanged")
                    }
        out.append(entry)
    assert next(forecasts, None) is None
    return out


def main(primary=None, extra=None):
    dest = BASE / "frames.json"
    if primary:
        dest.write_text(
            json.dumps(build(primary, extra), separators=(",", ":"), allow_nan=False)
            + "\n"
        )
    html = (
        (BASE / "view.html").read_text().replace("/*DATA*/", dest.read_text().strip())
    )
    out = BASE.parent / "results" / "regrasp.html"
    out.parent.mkdir(exist_ok=True)
    out.write_text(html)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("primary", type=Path, nargs="?")
    cli.add_argument("extra", type=Path, nargs="?")
    args = cli.parse_args()
    if bool(args.primary) != bool(args.extra):
        cli.error("supply both record directories or neither")
    main(args.primary, args.extra)
