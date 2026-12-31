"""Matched, fresh loaded trials. Both arms keep identical timing and noise."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

from relay.experiment import build

from .batch import safe
from .trial import Meter, program, survey


def arm(seed, park):
    L = 8 if seed % 2 == 0 else 12
    _, m, old, pressures, meta = build(seed, L)
    d = mj.MjData(m)
    jump = int(np.random.default_rng(seed + 715).integers(120, 301))
    updated, _, scan, _, _, _ = survey(
        m,
        d,
        old,
        meta,
        np.random.default_rng(91 * seed),
        False,
        0,
        park=park,
        jump=jump,
        correlated=seed % 1000 >= 32,
    )
    script, checks = program(updated, meta, pressures)
    met = Meter(len(old))
    matches = []
    for j, u in enumerate(script, 1):
        met.step(m, d, u)
        if j in checks:
            matches.append(met.ids == checks[j])
    if d.warning.number.any() or not np.isfinite(d.qpos).all():
        raise RuntimeError("solver")
    task = met.metrics()
    task["matches"] = matches
    success = (
        safe(scan)
        and scan["contaminated"] == 0
        and all(a == b for a, b in scan["roles"])
        and all(matches)
        and safe(task)
    )
    return {
        "seed": seed,
        "L": L,
        "jump": jump,
        "correlated": seed % 1000 >= 32,
        "park": park,
        "survey": scan,
        "task": task,
        "success": success,
    }


def pair(seed):
    return [arm(seed, False), arm(seed, True if seed < 65000 else "corners")]


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(parents=True, exist_ok=True)
    start = 65000 if "--corners" in sys.argv else 64000
    with ProcessPoolExecutor(5) as pool:
        pairs = list(pool.map(pair, range(start, start + 40)))
    (dest / ("guard.json" if start == 64000 else "corners.json")).write_text(
        json.dumps(pairs, indent=2) + "\n"
    )
    for cases in [pairs[:32], pairs[32:]]:
        for group in zip(*cases):
            print(
                len(group),
                group[0]["park"],
                sum(x["success"] for x in group),
                sum(not x["survey"]["lost_ticks"] for x in group),
                min(x["survey"]["min_normal_N"] for x in group),
                [
                    (x["seed"], x["jump"], x["survey"]["lost_ticks"][:3])
                    for x in group
                    if not x["success"]
                ],
            )
