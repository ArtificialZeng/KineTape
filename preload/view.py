"""Build a self-contained bilingual viewer from scores and downsampled records."""

import argparse
import json
from pathlib import Path

import numpy as np

from ballast.view import tape

from .report import BASE, PREVIOUS, historical, rows


def compact(data):
    previous = json.loads((PREVIOUS / "frames.json").read_text())
    old = list(historical([r for r in data if r["group"] == "receiver"]))
    for i, r in enumerate(data):
        if r["group"] == "receiver":
            r["old"] = old[i]
            r["prior"] = previous[i]["local"][0]
        policy = r.pop("policy")
        r["fraction"] = 1 / (policy["h"] + 1) if "h" in policy else None
        r["release"] = policy.get("release")
        r["commit"] = policy.get("commit")
        r["identified"] = all(
            policy.get(k) == r[k + "_ref"] for k in ("delay", "site", "parent")
        )


def main(folder=None):
    data = rows()
    compact(data)
    frames = BASE / "frames.json"
    if folder:
        out = []
        for r in data:
            name = "{seed}-{layout}-{kind}.npz".format(**r)
            with np.load(folder / name) as rec:
                out.append(
                    tape(rec["path"], r["start"], r["goal"]) if "start" in r else []
                )
        frames.write_text(json.dumps(out, separators=(",", ":")) + "\n")
    for r, trace in zip(data, json.loads(frames.read_text()), strict=True):
        r["trace"] = trace
    s = (BASE / "view.html").read_text()
    text = s.replace(
        "/*RECORDS*/", json.dumps(data, separators=(",", ":"), allow_nan=False)
    )
    dest = BASE.parent / "results" / "preload.html"
    dest.parent.mkdir(exist_ok=True)
    dest.write_text(text)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("folder", type=Path, nargs="?")
    main(cli.parse_args().folder)
