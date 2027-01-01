"""Create the offline viewer from frozen endpoints only."""

import json
from pathlib import Path


def build():
    here = Path(__file__).parent
    rows = []
    for name, groups in [
        ("scores", ["shift", "fixed", "noise", "flat"]),
        ("closure", ["shift", "noise"]),
    ]:
        for d in json.loads((here / (name + ".json")).read_text()):
            d["batch"] = groups.index(d["group"]) + (4 if name == "closure" else 0)
            for k in ("balance", "rigid", "closure", "drift"):
                if k in d:
                    d[k] = {p: d[k][p] for p in ("error", "positions", "status")}
            rows.append(d)
    page = (here / "page.html").read_text()
    return page.replace(
        "__DATA__", json.dumps(rows, separators=(",", ":"), allow_nan=False)
    )


if __name__ == "__main__":
    Path("results/recoil.html").write_text(build())
