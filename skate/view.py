"""Offline display. Interpolate no unmeasured motion."""

import json
from pathlib import Path

from .report import arm, read
from .summary import rows


def brief(r, name):
    a = arm(r, name)
    peek = {
        k: a.get(k)
        for k in [
            "state",
            "hit",
            "mm",
            "hold",
            "guide",
            "tree",
            "correct",
            "k_error",
            "gamma_error",
            "net_mm",
            "profile_rms_mm",
        ]
    }
    if "estimate" in a:
        # Scalar component along the true slide, for display only.
        factor = 1000 * sum(x * y for x, y in zip(a["axis"], r["world_axis"]))
        peek["profile"] = [round(factor * x, 4) for x in a["estimate"]]
    if "distances" in a and "adaptive" in r:
        peek["distances"] = a["distances"]
    return peek


def build():
    data = []
    for r in rows() + read():
        if "cone" in r:
            n = ["slow", "jump", "steady"].index(r["group"])
            names = ["cone", "step"]
        elif "pivot" in r:
            n = 3 + ["tip", "steady"].index(r["group"])
            names = ["adaptive", "pivot", "frozen"]
        else:
            n = 5 + ["fork", "random"].index(r["group"])
            names = ["adaptive", "always", "never"]
        item = {"seed": r["seed"], "g": n, "arms": [brief(r, k) for k in names]}
        if n < 3:
            item.update(
                ticks=r["ticks"], truth=[round(1.0e3 * x, 4) for x in r["profile"]]
            )
        data.append(item)
    data.sort(key=lambda x: x["g"])
    html = Path("skate/page.html").read_text()
    Path("results/skate.html").write_text(
        html.replace(
            "/*DATA*/", json.dumps(data, allow_nan=False, separators=(",", ":"))
        )
    )


if __name__ == "__main__":
    build()
