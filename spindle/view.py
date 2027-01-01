"""Embed the released decision tables in a self-contained interactive notebook."""

import json
from pathlib import Path

from . import outcomes, report


def main():
    folder = Path(__file__).parent
    data = report.rows() + [r for r in outcomes.rows() if not r["retrospective"]]
    target = folder.parent / "results" / "spindle.html"
    target.parent.mkdir(exist_ok=True)
    template = (folder / "viewer.html").read_text()
    target.write_text(
        template.replace(
            "/*RECORDS*/", json.dumps(data, separators=(",", ":"), allow_nan=False)
        )
    )


if __name__ == "__main__":
    main()
