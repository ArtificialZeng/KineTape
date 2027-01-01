"""Pack the studies into a standalone replay."""

import json
from math import degrees

from .report import ROOT, read


def variable(row):
    x = row["adjusted"]
    return {
        "seed": row["seed"],
        "goal_deg": degrees(row["goal"]),
        "cases": [
            {
                "success": x["success"],
                "reason": x["reason"],
                "port": x["port"],
                "track": [[s, y, lo, hi] for s, y, _v, _a, lo, hi in x["track"]],
                "rate": row["rate"],
                "angle_deg": degrees(row["rate"] * x["end"]),
            }
        ],
    }


def page():
    rows = read("strokes")
    arms = read("scores")
    audit = read("audit")
    for r, a in zip(arms, audit, strict=True):
        assert r["seed"] == a["seed"]
        r["audit"] = a
    data = json.dumps(
        [rows, arms, [variable(r) for r in read("uneven")]],
        ensure_ascii=False,
        separators=(",", ":"),
        allow_nan=False,
    )
    return (ROOT / "template.html").read_text().replace("@@DATA@@", data)


if __name__ == "__main__":
    (ROOT.parent / "results" / "keel.html").write_text(page())
