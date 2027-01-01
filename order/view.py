"""Build an offline, bilingual viewer from the published records."""

import json
from pathlib import Path

from .report import read


def build(rows, data, stress, metrics, edges, shortcut):
    entries = list(zip(rows, data, stress, strict=True))
    assert all(a["seed"] == b["seed"] for a, _, b in entries)
    payload = json.dumps(
        [entries, metrics, edges, shortcut], separators=(",", ":"), allow_nan=False
    )
    return (
        Path(__file__)
        .with_name("template.html")
        .read_text()
        .replace("__DATA__", payload)
    )


if __name__ == "__main__":
    Path("results/order.html").write_text(
        build(
            read("scores"),
            read("traces"),
            read("robust"),
            read("report"),
            read("boundary"),
            read("shortcut"),
        )
    )
