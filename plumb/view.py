"""Generate the portable twin and outcome explorer from the recorded tables."""

import json
from pathlib import Path

D = Path(__file__).resolve().parent


def read(name):
    return json.loads((D / name).read_text())


def page():
    rows = read("scores.json") + read("paired.json")
    data = []
    for row in rows:
        g = row["geometry"]["projected"]
        choices = row["actions"]
        data.append(
            [
                row["seed"],
                row["group"],
                row["n"],
                len(row["path"]),
                row["history"][-1]["decision"],
                row["passed"],
                row["history"][-1]["ticks"],
                sum(
                    p <= 1 and r <= 0.5
                    for p, r in zip(g["point_mm"], g["angle_deg"], strict=True)
                )
                if g
                else None,
                row["exact"],
                row["equiv"],
                *[
                    round(choices[k]["mm"], 4) if k in choices else None
                    for k in ("first", "bend", "proposed")
                ],
                round(choices["proposed"]["deg"], 4) if "proposed" in choices else None,
            ]
        )
    return (
        (D / "template.html")
        .read_text()
        .replace("@@BODY@@", json.dumps(read("example.json")))
        .replace("@@ROWS@@", json.dumps(data, separators=(",", ":")))
    )


if __name__ == "__main__":
    (D.parent / "results" / "plumb.html").write_text(page())
