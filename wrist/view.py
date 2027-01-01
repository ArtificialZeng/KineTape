"""Offline paired viewer, using only recorded relative cargo rotations."""

import json

import numpy as np

from .paired_score import METHODS, record
from .score import NAMES, ROOT, branch, load, row


def mode(d, name):
    actual = branch(d, name)
    r = row(d)
    reads = d["reads"][:1] if name == "early" else d["reads"]
    state = r[name]
    result = {
        "pass": state["success"],
        "physical": state["physical"],
        "fail": state["failure"],
        "order": (r["start"] if name == "early" else r["final"])["chain"],
        "tilts": max(0, len(reads) - 1),
        "risk": None if not reads else reads[-1]["risk"],
        "error": actual.get("orientation"),
        "command": actual.get("command"),
    }
    if "trace" in actual:
        result["trace"] = np.array(actual["trace"])[:, 6:10].round(6).tolist()
    return result


def pack(d, lower=None):
    modes = (
        {k: mode(d, k) for k in NAMES}
        if lower is not None
        else {k: mode(record(d, k), "ordered") for k in METHODS}
    )
    return {
        "seed": d["seed"],
        "chain": d["chain"],
        "turn": d["turn"],
        "parallel": d["parallel"],
        "lower": lower,
        "off": d.get("off", []),
        "modes": modes,
    }


if __name__ == "__main__":
    bounds = json.loads((ROOT / "bounds.json").read_text())["results"]
    data = [pack(d, b["lower"]) for d, b in zip(load(), bounds, strict=True)]
    data.extend(pack(d) for d in load(ROOT / "paired"))
    html = (
        (ROOT / "template.html")
        .read_text()
        .replace("/*DATA*/", json.dumps(data, separators=(",", ":"), allow_nan=False))
    )
    (ROOT.parent / "results" / "wrist.html").write_text(html)
