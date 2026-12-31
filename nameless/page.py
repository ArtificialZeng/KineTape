"""Build an offline viewer from the noisy three-view records alone."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def build():
    data = []
    for line in (ROOT / "data" / "partial.jsonl").read_text().splitlines():
        r = json.loads(line)
        noisy = r["micro"]
        sol = noisy.get("solution", {})
        data.append(
            {
                "name": r["model"].split("/")[-1][:-4],
                "seed": r["seed"],
                "n": r["n"],
                "start": r["start"],
                **{
                    k: noisy.get(k)
                    for k in (
                        "passed",
                        "stop",
                        "effort",
                        "hold",
                        "direct_effort",
                        "graph",
                    )
                },
                **{k: noisy["packet"][k] for k in ("clouds", "goal", "target")},
                **{k: sol.get(k) for k in ("edges", "ids", "tip")},
            }
        )
    page = (
        (ROOT / "viewer.in")
        .read_text()
        .replace("DATA_HERE", json.dumps(data, separators=(",", ":")))
    )
    (ROOT.parent / "results" / "nameless.html").write_text(page)


if __name__ == "__main__":
    build()
