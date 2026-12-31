"""Make an offline viewer including the run with no transport trajectory."""

import json

from bough.view import encode

from .score import ROOT, load


def display(d, r):
    if "branches" in d:
        o = encode(d)
        for key, b in o["branches"].items():
            b["passed"] = r[key]["joint"]
        for key in ("slow", "plain"):
            o[key] = d[key]["depth"]
    else:
        o = {k: d[k] for k in ("seed", "truth", "path", "source", "ports", "impact")}
        o.update(branches={}, use=[], sufficient=False, order=d["reach"][-1]["order"])
    o.update(
        accepted=r["accept"],
        seconds=d["seconds"],
        reach=d["reach"],
        k=d.get("k"),
        kg=d.get("estimate"),
        actual=d["mass"],
    )
    return o


if __name__ == "__main__":
    scores = json.loads((ROOT / "scores.json").read_text())
    data = [display(d, r) for d, r in zip(load(), scores["results"], strict=True)]
    rows = json.dumps(data, separators=(",", ":"), allow_nan=False)
    (ROOT.parent / "results" / "ripple.html").write_text(
        (ROOT / "template.html").read_text().replace("/*ROWS*/", rows)
    )
