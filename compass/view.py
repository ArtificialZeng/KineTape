"""Encode measurement strips, exact input clocks, decisions and evaluator data."""

import json

from .score import CASES, ROOT, load


def export(row):
    d = row["run"]
    view = {k: row[k] for k in ["seed", "source", "impact", "mass", "disturbance"]}
    view.update(ready=d["ready"], estimate=d["estimate"], initial=d["initial"])
    for case in CASES:
        if case not in d:
            continue
        data = d[case]
        view[case] = {
            "rules": data["rules"],
            "windows": [
                {
                    k: w[k]
                    for k in (
                        "A",
                        "b",
                        "eps",
                        "truth",
                        "center",
                        "radius",
                        "clock",
                        "status",
                        "valid",
                    )
                }
                for w in data["windows"]
            ],
        }
    return view


if __name__ == "__main__":
    encoded = json.dumps(
        [export(r) for r in load()], separators=(",", ":"), allow_nan=False
    )
    (ROOT.parent / "results" / "compass.html").write_text(
        (ROOT / "template.html").read_text().replace("/*ROWS*/", encoded)
    )
