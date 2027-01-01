"""Generate the standalone paired viewer using only the frozen ledgers."""

import json
from itertools import permutations
from pathlib import Path

from screw.order import canonical

ROOT = Path(__file__).parent


def assemble():
    main = json.loads((ROOT / "scores.json").read_text())
    rest = json.loads((ROOT / "calibrated.json").read_text())
    cases = []
    for row in main + rest:
        tasks = []
        for t in row["tasks"].values():
            v = t["final"]
            data = {
                "initial": t["initial"],
                "n": t["stages"][-1]["samples"],
                "why": v["reason"],
                "point": t["point"]["delivery"],
                "early": t["early"]["checked"],
            }
            if v["checked"]:
                for key in (
                    "orders",
                    "actual",
                    "cover",
                    "classes",
                    "progress",
                    "strict",
                ):
                    if key in v:
                        data[key] = v[key]
                data["moves"] = len(v.get("queries", []))
            tasks.append(data)
        orders = sorted({canonical(p, row["kind"]) for p in permutations(row["truth"])})
        assert all("classes" not in t or len(orders) == t["classes"] for t in tasks)
        cases.append(
            {
                "id": row["seed"],
                "tasks": tasks,
                "truth": canonical(row["truth"], row["kind"]),
                "kind": row["kind"],
                "orders": orders,
            }
        )
    template = (ROOT / "template.html").read_text()
    (ROOT.parent / "results/warrant.html").write_text(
        template.replace("PAIRS_HERE", json.dumps(cases, separators=(",", ":")))
    )


if __name__ == "__main__":
    assemble()
