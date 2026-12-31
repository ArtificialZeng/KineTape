"""Fresh primary and noise cohorts. Score each live attempt once."""

import json
import sys
from pathlib import Path

import numpy as np

from stranger.batch import dump

from .bench import trial


def summarize(rows):
    out = {}
    for key in ("precise", "noise"):
        trials = [r for r in rows if r["cohort"] == key]
        launched = [r for r in trials if r["stop"] == "open-loop"]
        out[key] = part = {
            "count": len(trials),
            "trees": sum(r.get("graph", False) for r in trials),
            "all_points": sum(r.get("points", False) for r in trials),
            "launches": len(launched),
            "passed": sum(r["passed"] for r in trials),
            "bad_launches": sum(not r["passed"] for r in launched),
            "stop": {
                s: sum(r["stop"] == s for r in trials)
                for s in sorted({r["stop"] for r in trials})
            },
            "views": {
                str(s): sum(r["attempts"][-1]["views"] == s for r in launched)
                for s in sorted({r["attempts"][-1]["views"] for r in launched})
            },
        }
        for metric in ("hold", "remaining", "maximum", "commit", "gain_error"):
            vals = [r[metric] for r in launched]
            if vals:
                part[metric] = [min(vals), float(np.median(vals)), max(vals)]
    return out


if __name__ == "__main__":
    src, dest = map(Path, sys.argv[1:3])
    (dest / "packets").mkdir(exist_ok=True, parents=True)
    rows = []
    with (dest / "results.jsonl").open("w") as f:
        for key, base, rho, noise in [
            ("precise", 97000, 0.0, 0.0),
            ("noise", 98000, 5e-6, 1e-6),
        ]:
            for i in range(8):
                for j in range(4):
                    seed = base + 4 * i + j
                    row, packet = trial(src, i, seed, rho, noise)
                    row["cohort"] = key
                    rows.append(row)
                    print(dump(row), file=f, flush=True)
                    packet["target"] = (
                        int(packet["target"]) if packet["target"] is not None else -1
                    )
                    np.savez_compressed(dest / "packets" / str(seed), **packet)
                    print(
                        seed,
                        row["stop"],
                        row.get("graph"),
                        row["passed"],
                        row.get("hold"),
                        flush=True,
                    )
    (dest / "summary.json").write_text(json.dumps(summarize(rows), indent=2) + "\n")
