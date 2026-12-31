"""Position-only sensing, motor efforts and untracked synthetic XYZ clouds."""

import json
import sys
from pathlib import Path

import numpy as np

from stranger.batch import dump

from .run import trial


def report(rows):
    out = {}
    for label in ["primary", "stress"]:
        cohort = [r for r in rows if r["cohort"] == label]
        done = [r for r in cohort if r["stop"] == "open-loop"]
        part = out[label] = {
            "count": len(cohort),
            "executed": len(done),
            "passed": sum(r["passed"] for r in cohort),
            "stops": {
                s: sum(r["stop"] == s for r in cohort)
                for s in sorted({r["stop"] for r in cohort})
            },
            "commit_ms": {
                str(t): sum(round(1000 * r["commit"]) == t for r in done)
                for t in [320, 700, 1080, 1460]
            },
            "tree": sum(r["points"] and r["tree"] for r in done),
            "held": sum(r["hold"] <= 0.002 for r in done),
            "better_transfer": sum(
                r["velocity_error"] < r["backward_error"] for r in done
            ),
        }
        if done:
            for name in ["", "raw_", "smooth_"]:
                part[name + "effort_ok"] = sum(
                    r[name + "maximum"] <= 0.055 for r in done
                )
                if name:
                    part["beats_" + name + "rms"] = sum(
                        r["rms"] < r[name + "rms"] for r in done
                    )
            for key in (
                "hold",
                "remaining",
                "maximum",
                "raw_rms",
                "smooth_rms",
                "rms",
                "velocity_error",
                "backward_error",
            ):
                a = [r[key] for r in done]
                part[key] = [min(a), float(np.median(a)), max(a)]
    return out


if __name__ == "__main__":
    root = Path(sys.argv[1])
    out = Path(sys.argv[2])
    (out / "packets").mkdir(exist_ok=True, parents=True)
    rows = []
    with (out / "results.jsonl").open("w") as f:
        for label, n, base, error in [
            ("primary", 4, 94000, 1e-6),
            ("stress", 2, 95000, 5e-6),
        ]:
            for i in range(8):
                for j in range(n):
                    row, packet = trial(root, i, base + i * n + j, error)
                    row["cohort"] = label
                    rows.append(row)
                    np.savez_compressed(out / "packets" / str(row["seed"]), **packet)
                    print(dump(row), file=f, flush=True)
                    print(
                        row["seed"],
                        row["stop"],
                        row["passed"],
                        row.get("hold"),
                        row.get("maximum"),
                        flush=True,
                    )
    (out / "summary.json").write_text(
        json.dumps(json.loads(dump(report(rows))), indent=2) + "\n"
    )
