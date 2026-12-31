"""Single-pass fixed cohorts, including refusals and original sensor packets."""

import json
import sys
from pathlib import Path

import numpy as np

from nameless.models import SOURCES
from stranger.batch import dump

from .arena import trial


def summarize(rows):
    summary = {}
    for name in ("main", "stress"):
        group = [r for r in rows if r["cohort"] == name]
        done = [r for r in group if r["stop"] == "open-loop"]
        steering = [r for r in done if "steer" in r]
        early = [r for r in group if isinstance(r.get("early_error"), (int, float))]
        report = summary[name] = {
            "count": len(group),
            "launched": len(done),
            "passed": sum(r["passed"] for r in done),
            "stops": {
                k: sum(r["stop"] == k for r in group)
                for k in sorted({r["stop"] for r in group})
            },
            "commit_ms": {
                str(k): sum(round(1000 * r["commit"]) == k for r in done)
                for k in [320, 700, 1080, 1460]
            },
            "graph": sum(r["graph"] for r in done),
            "points": sum(r["points"] for r in done),
            "held": sum(r["hold"] <= 0.002 for r in done),
            "force_ok": sum(r["max_error"] <= 0.055 for r in done),
            "rank_deficient": sum(
                r["attempts"][-1]["rank"] < r["attempts"][-1]["parameters"]
                for r in done
            ),
            "width_exceeded": sum(
                r["max_error"] > r["attempts"][-1]["width"] for r in done
            ),
            "early_rejects": len(early),
            "early_fail_force": sum(r["early_error"] > 0.055 for r in early),
            "steered": len(steering),
            "steer_closer": sum(r["remaining"] < r["before_steer"] for r in steering),
            "three_clouds": sum(r["attempts"][-1]["clouds"] == 3 for r in done),
        }
        if done:
            for key in (
                "start",
                "remaining",
                "speed",
                "arrival",
                "hold",
                "drift",
                "max_error",
                "rms_error",
                "independent_rms",
                "coupled_rms",
                "work",
                "travel",
                "peak",
            ):
                a = [r[key] for r in done]
                report[key] = [min(a), float(np.median(a)), max(a)]
    return summary


if __name__ == "__main__":
    src = Path(sys.argv[1])
    dest = Path(sys.argv[2])
    dest.mkdir(exist_ok=True, parents=True)
    rows = []
    with (dest / "flight.jsonl").open("w") as f:
        for tag, num, base, noise in [
            ("main", 6, 91000, 0.0),
            ("stress", 2, 92000, 1e-6),
        ]:
            for i in range(len(SOURCES)):
                for j in range(num):
                    row = trial(src, i, base + i * num + j, velocity_error=noise)
                    row["cohort"] = tag
                    print(dump(row), file=f, flush=True)
                    print(
                        row["seed"],
                        row["stop"],
                        row["passed"],
                        row.get("commit"),
                        row.get("hold"),
                        flush=True,
                    )
                    rows.append(row)
    (dest / "summary.json").write_text(
        json.dumps(json.loads(dump(summarize(rows))), indent=2) + "\n"
    )
