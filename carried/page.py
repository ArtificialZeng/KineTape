"""Compile one offline viewer from the first preselected layout and paired studies."""

import json
from pathlib import Path

import numpy as np

root = Path(__file__).resolve().parent
data = root / "data"
shared = (root.parent / "relay/template.html").read_text()
css = shared.split("<style>")[1].split("</style>")[0]
projection = shared[shared.index("function setup(") : shared.index("function map(")]
page = (root / "viewer.html").read_text()
with np.load(data / "trace-62000.npz") as d:
    frames = {
        name: np.round(d[name], 8).tolist()
        for name in ["survey", "updated", "stale", "P"]
    }
pairs = []
for path in ["guard", "corners"]:
    cases = json.loads((data / (path + ".json")).read_text())
    pairs.append(
        [
            [[r["seed"], r["success"], r["survey"]["min_normal_N"]] for r in pair]
            for pair in cases
        ]
    )
bundle = json.dumps(
    dict(
        **frames, pairs=pairs, layout=json.loads((data / "cases.json").read_text())[0]
    ),
    separators=(",", ":"),
)
text = (
    page.replace("/* SHARED */", css)
    .replace("/* PROJECTION */", projection)
    .replace("/* DATA */", bundle)
)
(root.parent / "results/carried.html").write_text(text)
