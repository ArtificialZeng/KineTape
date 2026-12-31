"""New damage states, with one before/after calibration and shared trajectories."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .experiment import AMP, HEIGHT, NOISE, build, play, sense
from .model import H4, decode, grid, handoff
from .repair import repair, stripes


def case(seed):
    L = 8 if seed < 42016 else 12
    n = L * L
    rng = np.random.default_rng(17 * seed)
    empty, loaded, before, p, meta = build(seed, L)
    labels, edges = grid(L)
    eps = NOISE / AMP
    old = decode(sense(empty, H4[labels]) + rng.uniform(-eps, eps, (n, 4)))
    old[(~np.eye(n, dtype=bool)) & (old > 0)] = 0.0
    # Physics only. Independent anchor changes, unknown sizes, no paired endpoints.
    links = [(i, j) for i, j in edges if before[i, j] < 0]
    drift = rng.uniform(0.82, 1.18, n)
    active = set()
    removed = []
    after = before.copy()
    after[np.diag_indices(n)] += before.sum(1) * (drift - 1.0)
    for m in [empty, loaded]:
        m.jnt_stiffness[:n] *= drift
    for idx in rng.permutation(len(links)):
        i, j = links[idx]
        if i in active or j in active:
            continue
        active.update([i, j])
        fraction = rng.uniform(0.40, 1.0)
        change = -before[i, j] * fraction
        for m in [empty, loaded]:
            m.tendon_stiffness[idx] *= 1 - fraction
        after[i, j] += change
        after[j, i] += change
        after[i, i] -= change
        after[j, j] -= change
        removed.append((i, j))
        if len(removed) == n // 4:
            break
    Y = sense(empty, stripes(L)) + rng.uniform(-eps, eps, (n, 2))
    est, guesses = repair(old, Y, eps)
    outcomes = {}
    for name, A in [("stale", old), ("two", est)]:
        scores, t, pose = play(loaded, (handoff(A, p, HEIGHT), A), record=seed == 42000)
        scores["max_entry_error"] = float(np.max(abs(A - after)))
        outcomes[name] = scores
        if seed == 42000:
            meta[name + "_track"] = np.c_[t[4::5], pose].round(8)
    meta.update(damaged=removed, reported=guesses, outcomes=outcomes)
    return meta


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(case, range(42000, 42024)))
    np.savez_compressed(
        dest / "damaged.npz", **{k: rows[0].pop(k + "_track") for k in ["stale", "two"]}
    )
    (dest / "damage.json").write_text(json.dumps(rows, separators=(",", ":")) + "\n")
    print(
        "damaged",
        sum(len(r["damaged"]) for r in rows),
        "exact",
        sum(set(r["damaged"]) == set(r["reported"]) for r in rows),
    )
    for n in ["stale", "two"]:
        a = [r["outcomes"][n] for r in rows]
        print(
            n,
            "passed",
            sum(
                all(s["keyframes"])
                and s["peak_height_error_mm"] <= 0.1
                and s["peak_tilt_deg"] <= 0.1
                for s in a
            ),
        )
        for k in ["peak_height_error_mm", "peak_tilt_deg", "max_entry_error"]:
            print(k, np.percentile([s[k] for s in a], [50, 100]))
