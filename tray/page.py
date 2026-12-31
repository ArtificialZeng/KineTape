"""Pack time-aligned, measured trajectory samples from the second cohort."""

import json

import numpy as np

from .compare import ROOT, load
from .watch import RULES


def package(r, last):
    def convert(key):
        t = np.array(r[key])
        dt = np.round(1000 * (t[:, 0] - r["start"] * 0.0005)).astype(int)
        delta = (t[:, [4, 5, 1, 2]] - np.tile(r["destination"][:2], 2)) * 1000
        return np.column_stack((dt, delta.round(3)))[dt >= 0].tolist()

    action = r["rules"]["watch"]["at"]
    return {
        "seed": r["seed"],
        "model": r["model"].split("/")[1].split(".")[0],
        "time": None if r["time"] is None else round(1000 * r["time"]),
        "mass": round(r["mass"], 3),
        "friction": round(r["mu"], 3),
        "nominal": convert("trace"),
        "watch": convert("watch_trace") if action is not None else [],
        "events": [
            [
                x["clock"],
                x["action"],
                round(x["change"] * 1000, 2),
                round(x["defect"], 6),
            ]
            for x in r["windows"]
            if action is None or x["clock"] <= action
        ],
        "score": [
            None if "peak" not in v else 1000 * v["peak"]
            for v in [*(r["rules"][k] for k in RULES), last]
        ],
    }


if __name__ == "__main__":
    final = [json.loads(x) for x in (ROOT / "last.jsonl").read_text().splitlines()]
    data = []
    for r, last in zip(load(ROOT), final, strict=True):
        assert r["seed"] == last["seed"] and r["case"] == last["case"]
        data.append(package(r, last))
    t = ROOT.parent.joinpath("viewer.in").read_text()
    (ROOT.parents[1] / "results/tray.html").write_text(
        t.replace("@RECORDS@", json.dumps(data, separators=(",", ":")))
    )
