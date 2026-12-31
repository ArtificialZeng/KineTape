"""Explorer of actual frozen commands under user-selected gravity."""

import json
from pathlib import Path


def simplify(d):
    a = d["active"]
    t = a["test"]
    return [
        a["seed"],
        a["shape"],
        a["n"],
        a["reads"],
        [t["constant"], *t["coefficients"]],
        t["audit"],
        t["up"],
        t["radius"],
        t["held"]["worst_goal"],
        t["unchanged"]["worst_goal"],
        max(b - a for a, b in zip(t["mass_lo"], t["mass_hi"], strict=True)),
    ]


if __name__ == "__main__":
    r = Path(__file__).parent
    items = [
        simplify(json.loads(line))
        for line in (r / "data/cases.jsonl").read_text().splitlines()
    ]
    (r.parent / "results/gravity.html").write_text(
        (r / "viewer.in")
        .read_text()
        .replace("__CASES__", json.dumps(items, separators=(",", ":")))
    )
