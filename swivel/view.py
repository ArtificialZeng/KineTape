"""Pack the six selector interventions and all frozen outcomes into one page."""

import json

import numpy as np

from .score import ROOT, load


def display(d, twin=None):
    row = {k: d[k] for k in ("output", "ratio")}
    if twin:
        row.update(seed=twin["seed"], off=twin["ports"], turn=twin["turn"])
    else:
        row.update(
            seed=d["seed"],
            off=d.get("off", []),
            turn=d["turn"],
            failure=d.get("failure"),
        )
    row["first"] = d.get("readings", [None])[0]
    row["modes"] = {}
    for k, b in d["branches"].items():
        out = row["modes"][k] = {
            j: b.get(j)
            for j in [
                "drive",
                "gain",
                "readings",
                "extra",
                "cost",
                "yaw_error",
                "failure",
                "radius",
            ]
        }
        if "trace" in b:
            x = np.asarray(b["trace"])
            out["trace"] = x[:, [3, 4, 6]].round(6).tolist()
    return row


if __name__ == "__main__":
    t = json.loads((ROOT / "twins.json").read_text())
    data = [display(w, t) for w in t["worlds"]] + [display(d) for d in load()]
    text = (
        (ROOT / "template.html")
        .read_text()
        .replace("/*DATA*/", json.dumps(data, separators=(",", ":"), allow_nan=False))
    )
    (ROOT.parent / "results" / "swivel.html").write_text(text)
