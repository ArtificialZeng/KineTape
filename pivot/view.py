"""Build a portable viewer with the complete case index from archived JSON."""

import json
from math import dist
from pathlib import Path


def read(name):
    return json.loads(Path(f"pivot/{name}.json").read_text())


def build():
    twins = read("twins")
    pairs = read("pairs")
    rows = read("scores")
    for row in rows:
        goal = [1000 * x for x in row["goal"]]
        row["progress"] = (
            [20]
            + [round(dist(y, goal), 5) for y in row["track_mm"]]
            + [round(dist([1000 * x for x in row["final"]], goal), 5)]
        )
        for y in [
            "track_mm",
            "trace",
            "anchors",
            "axes",
            "directions",
            "offsets",
            "track",
        ]:
            row.pop(y)
    data = json.dumps(twins + pairs + rows, allow_nan=False, separators=(",", ":"))
    html = Path("pivot/page.html").read_text().replace("/*DATA*/", data)
    Path("results/pivot.html").write_text(html)


if __name__ == "__main__":
    build()
