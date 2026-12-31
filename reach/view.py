"""A self-contained view of the scored motion and a separate idealized decision."""

import json

import numpy as np

from .audit import joined
from .score import METHODS, ROOT


def export(row):
    scene = {k: row[k] for k in ("seed", "source", "truth", "mass", "oblique")}
    scene["branches"] = []
    for k in (*METHODS, "shuffle"):
        r = row[k]
        xyz = (np.array(r["tip"]) - row["goal"]) * 1000
        scene["branches"].append(
            {
                "xyz": xyz.round(3).tolist(),
                "meters": r["tip_path"],
                "work": r["positive_work"],
                "order": r.get("order"),
                "success": r["forced"],
                "declined": k == "direct" and not r["ready"],
                "error": r.get("error"),
                "failure": r.get("failure"),
                "grams": None
                if "estimate" not in r
                else round(1000 * r["estimate"], 2),
                "checks": [[d["tick"] * 0.08, d["ready"]] for d in r["attempts"]],
            }
        )
    return scene


if __name__ == "__main__":
    encoded = json.dumps([export(r) for r in joined()], separators=(",", ":"))
    (ROOT.parent / "results" / "reach.html").write_text(
        (ROOT / "template.html").read_text().replace("/*ROWS*/", encoded)
    )
