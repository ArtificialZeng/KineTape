"""Generate an offline side-by-side viewer with the repository's pad projection."""

import json
from pathlib import Path

import numpy as np

root = Path(__file__).resolve().parent
source = (root.parent / "relay/template.html").read_text()
projection = source[source.index("function setup(") : source.index("function map(")]
for old, new in [
    ("render(v)", "render(v,id)"),
    ("setup('world')", "setup(id)"),
    ("w/556", "w/594"),
    ("(h-43)/299", "(h-18)/326"),
    ("pos,173", "pos,193"),
    ("pos,170", "pos,190"),
    ("length:64", "length:81"),
    ("i/8)-3.5", "i/9)-4"),
    ("i%8-3.5", "i%9-4"),
    ("[1,8]", "[1,9]"),
    ("+j<64", "+j<81"),
    ("j===8", "j===9"),
    ("i%8<7", "i%9<8"),
    ("v[77+i]", "v[94+i]"),
    ("plate,160", "plate,180"),
    ("*150", "*170"),
    ("*123", "*143"),
]:
    projection = projection.replace(old, new)
d = np.load(root / "data/first.npz")
track = []
for key in ["aligned", "coded"]:
    task = d[key + "_fit"].copy()
    task[:, 1] -= 1000 * (d[key + "_target"] - 0.012)
    track.append(np.vstack([d[key + "_transfer"], task]).round(8).tolist())
first = json.loads((root / "data/cases.json").read_text())[0]
bundle = json.dumps(
    {"tracks": track, "offsets": [first[k]["offsets"] for k in ["aligned", "coded"]]},
    separators=(",", ":"),
)
page = (
    (root / "demo.html")
    .read_text()
    .replace("/* PROJECTION */", projection)
    .replace("/* DATA */", bundle)
)
(root.parent / "results/transfer.html").write_text(page)
