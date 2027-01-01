"""Build a portable viewer from the ledgers and the witness geometry."""

import json
from pathlib import Path

from .twins import Twin


def build():
    root = Path(__file__).parent
    pair = json.loads((root / "twins.json").read_text())
    pair["slider"] = Twin(False).m.jnt_axis[1].tolist()
    rows = []
    for name in ["scores", "follow", "guard"]:
        for r in json.loads((root / (name + ".json")).read_text()):
            data = {
                k: r[k]
                for k in (
                    "seed",
                    "kind",
                    "true_order",
                    "strict",
                    "delivery",
                    "reason",
                    "noise",
                )
            }
            data["group"] = name
            data["reads"] = r["log"][-1][0] if r["log"] else 0
            data["types"] = r.get("model", {}).get("kind", [])
            for key in (
                "order",
                "hold",
                "parked",
                "progress",
                "direct_error",
                "classes",
                "kept",
            ):
                if key in r:
                    data[key] = r[key]
            rows.append(data)
    template = (root / "template.html").read_text()
    html = template.replace("PAIR_DATA", json.dumps(pair)).replace(
        "ROW_DATA", json.dumps(rows, separators=(",", ":"))
    )
    (root.parent / "results" / "screw.html").write_text(html)


if __name__ == "__main__":
    build()
