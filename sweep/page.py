"""Generate a compact error comparison for each matched trajectory."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def build():
    data = []
    for line in (ROOT / "data" / "results.jsonl").read_text().splitlines():
        r = json.loads(line)
        data.append(
            {
                "id": r["seed"],
                "name": r["model"].split("/")[-1][:-4].upper(),
                "group": r["cohort"],
                "passed": r["passed"],
                "stop": r["stop"],
                "samples": r["attempts"][-1]["samples"],
                "errors": [r.get(k) for k in ("rms", "smooth_rms", "raw_rms")],
                "maxima": [
                    r.get(k) for k in ("maximum", "smooth_maximum", "raw_maximum")
                ],
                "hold": r.get("hold"),
                "gate": r["attempts"][-1].get("rms"),
            }
        )
    html = (
        (ROOT / "viewer.in")
        .read_text()
        .replace("DATA_HERE", json.dumps(data, separators=(",", ":")))
    )
    (ROOT.parent / "results" / "sweep.html").write_text(html)


if __name__ == "__main__":
    build()
