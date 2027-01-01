"""Build a bilingual offline browser of the two paired studies."""

import json

from .report import HERE, read


def build():
    data = {k: read(k) for k in ("duel", "models", "scores", "report", "followup")}
    serial = json.dumps(data, allow_nan=False, separators=(",", ":")).replace(
        "<", r"\u003c"
    )
    return (HERE / "template.html").read_text().replace("/*RECORDS*/", serial)


if __name__ == "__main__":
    (HERE.parent / "results" / "unfold.html").write_text(build())
