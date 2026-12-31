"""Offline decision explorer from paired measurement histories."""

import json
from pathlib import Path


def timeline(row):
    def path(w):
        outcome = w["results"]["active"]
        return {
            "line": [
                [round(e["bound_N"], 3), [row["tips"][i] for i in e.get("split", [])]]
                for e in outcome["history"]
            ],
            "pick": outcome["decision"],
            "total": outcome["queries"],
            "fixed": w["results"]["ordered"]["queries"],
            "all": w["results"]["all"]["queries"],
        }

    return [row["seed"], *[path(w) for w in row["worlds"]]]


if __name__ == "__main__":
    root = Path(__file__).parent
    data = json.loads((root / "data/cases.json").read_text())
    src = (root / "view.html.in").read_text()
    src = src.replace(
        "__HISTORIES__", json.dumps(list(map(timeline, data)), separators=(",", ":"))
    )
    (root.parent / "results/ask.html").write_text(src)
