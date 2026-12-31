"""Embed lane-local MuJoCo data, retaining the measured gaps at full precision."""

import json
from pathlib import Path

import numpy as np

from .check import ROOT
from .controller import DATA


def generate():
    with np.load(ROOT / "results/shared_speeds.npz") as z:
        fast = z["schedule"][7].reshape(8, 8)[:, 1:]
    with np.load(DATA / "multiple.npz") as z:
        source = dict(
            fast=fast.tolist(),
            gaps=z["gaps"].tolist(),
            hits=(z["contacts"] > 0).astype(int).tolist(),
            travel=z["travel"].tolist(),
        )
    template = Path(__file__).with_name("fleet.html").read_text()
    (ROOT / "results/one-snapshot.html").write_text(
        template.replace("/*LANES*/", json.dumps(source, separators=(",", ":")))
    )


if __name__ == "__main__":
    generate()
