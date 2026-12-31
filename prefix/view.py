"""Build a portable bilingual replay using only the saved prefix estimates."""

import json
from pathlib import Path

from score import EPS, decision

ROOT = Path(__file__).resolve().parent
rows = json.loads((ROOT / "traces.json").read_text())
hashes = json.loads((ROOT / "sha256.json").read_text())
data = []
for row in rows:
    data.append(
        {
            "file": row["key"],
            "dup": list(hashes.values()).count(hashes[row["key"]]) > 1,
            "g": row["grams"],
            "events": {
                e: [decision(row, e, task) for task in ("threshold", "precision")]
                for e in EPS
            },
            "series": [
                [
                    h["mass"]["closed"],
                    h["mass"]["raw"],
                    h["forecast"]["closed"],
                    h["remaining"],
                    *[h["bounds"][e] for e in EPS],
                ]
                for h in row["history"]
            ],
        }
    )
template = (ROOT / "template.html").read_text()
(ROOT.parent / "results" / "prefix.html").write_text(
    template.replace("/*RECORDS*/", json.dumps(data, separators=(",", ":")))
)
