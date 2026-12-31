"""Package two paired trajectories into a single offline HTML page."""

import json
from pathlib import Path

import numpy as np

root = Path(__file__).resolve().parent
records = []
for source, series, keys in [
    ("damage", "damaged", ["stale", "two"]),
    ("runs", "replay", ["blend", "four"]),
]:
    case = json.loads((root / f"data/{source}.json").read_text())[0]
    with np.load(root / f"data/{series}.npz") as tracks:
        records.append(
            {
                "case": case,
                "keys": keys,
                "frames": [tracks[key].tolist() for key in keys],
            }
        )
dest = root.parent / "results/relay.html"
payload = json.dumps(records, separators=(",", ":"))
dest.write_text((root / "template.html").read_text().replace("/* RECORDS */", payload))
