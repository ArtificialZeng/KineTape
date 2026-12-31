"""Render the recorded paths and decisions in an offline HTML file."""

import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent


def build():
    rows = []
    for line in (ROOT / "data" / "flight.jsonl").read_text().splitlines():
        r = json.loads(line)
        row = {
            k: r.get(k)
            for k in (
                "seed",
                "cohort",
                "n",
                "attempts",
                "start",
                "goal",
                "trace",
                "remaining",
                "commit",
                "steer",
                "hold",
                "passed",
                "max_error",
                "early_error",
                "speed",
            )
        }
        row["name"] = r["name"].split("/")[-1][:-4].upper()
        if "effort_samples" in r:
            row["forces"] = np.asarray(r["effort_samples"][:2]).round(7).tolist()
        rows.append(row)
    page = (
        (ROOT / "viewer.in")
        .read_text()
        .replace("DATA_HERE", json.dumps(rows, separators=(",", ":")))
    )
    (ROOT.parent / "results" / "glide.html").write_text(page)


if __name__ == "__main__":
    build()
