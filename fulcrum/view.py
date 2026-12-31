"""Package every paired outcome. Only the display trace is downsampled."""

import json

import numpy as np

from .score import NAMES, ROOT, branch, load, row


def compact(d):
    r = row(d)
    entry = {
        k: d[k]
        for k in (
            "seed",
            "n",
            "turn",
            "estimate",
            "local",
            "off",
            "path",
            "order",
            "source",
        )
    }
    entry["true"] = [d["transmission"][i] for i in d["off"]]
    entry["modes"] = {}
    for key in NAMES:
        b = branch(d, key)
        m = entry["modes"][key] = {
            k: b.get(k)
            for k in ("reads", "command", "gain", "radius", "yaw_error", "failure")
        }
        m.update(
            success=r[key]["success"],
            physical=r[key]["physical"],
            covered=r[key]["covered"],
        )
        if "trace" in b:
            x = np.array(b["trace"])
            m["trace"] = x[:, [3, 4, 6]].round(7).tolist()
    return entry


if __name__ == "__main__":
    data = [compact(d) for d in load()]
    page = (ROOT / "template.html").read_text()
    text = page.replace(
        "/*DATA*/", json.dumps(data, allow_nan=False, separators=(",", ":"))
    )
    (ROOT.parent / "results" / "fulcrum.html").write_text(text)
