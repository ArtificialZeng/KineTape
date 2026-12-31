"""Test one deferred force measurement on fresh no-reference menus."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from .heldout import run


def case(seed):
    return run(seed, complete=True)


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(case, range(81001, 81048, 2)))
    stats = {}
    for name, subset in [("crossings", rows[:12]), ("uniform", rows[12:])]:
        a = {
            "total": len(subset),
            "score_two": sum(v["score_only_depth"] is not None for v in subset),
            "executable_two": sum(v["depth"] is not None for v in subset),
            "deferred": sum(v["deferred"] for v in subset),
            "queries": sum(v["queries"] for v in subset),
            "three": sum(v["queries"] == 3 for v in subset),
            "all_relevant": sum(len(v["actions"]) + 1 for v in subset),
            "passed": sum(v["physical"]["passed"] for v in subset),
            "certified": sum(v["bound_N"] <= 0.15 for v in subset),
            "exact": int(sum(v["excess_N"] < 1e-9 for v in subset)),
            "max_bound_N": max(v["bound_N"] for v in subset),
            "max_excess_N": max(v["excess_N"] for v in subset),
        }
        stats[name] = a
    (dest / "complete.json").write_text(json.dumps(rows, separators=(",", ":")) + "\n")
    (dest / "complete_summary.json").write_text(json.dumps(stats, indent=2) + "\n")
