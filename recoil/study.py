"""Fresh MuJoCo trials, branching once at the start of delivery."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .plant import Rig
from .policy import deliver, learn

GROUPS = {
    "shift": (2311000, 96),
    "fixed": (2312000, 48),
    "noise": (2313000, 24),
    "flat": (2314000, 8),
}


def plain(x):
    if isinstance(x, (np.ndarray, np.generic)):
        return x.tolist()
    raise TypeError(type(x))


def trial(args, identify=learn, act=deliver, arms=("balance", "rigid")):
    seed, kind, directory = args
    r = Rig(
        seed,
        slide=kind in ("shift", "noise"),
        flat=kind == "flat",
        noise=0.006 if kind == "noise" else 0.001,
    )
    model = identify(r.n, r.move, r.latch)
    path = np.zeros(r.n, bool)
    j = r.holder
    while j != -1:
        path[j] = True
        j = r.parent[j]
    row = {
        "seed": seed,
        "group": kind,
        "parent": r.parent,
        "theta": r.theta,
        "c": r.c,
        "p": r.p,
        "holder": r.holder,
        "path": path,
        "goal": r.goal,
        "history": model["history"],
        "n": len(r.raw),
        "speed": max(r.vel),
        "home": max(r.events),
        "jump": getattr(r, "jump", None),
    }
    arrays = {"true_axes": r.axes}

    def save(name, raw, truth, shifts):
        if not raw:
            return
        for keys, values in [
            (("mode", "u", "q", "att", "a"), raw),
            (("dx", "qerr", "offset", "velocity", "point"), truth),
        ]:
            for key, stack in zip(keys, zip(*values), strict=True):
                if key == "velocity":
                    stack = [np.pad(x, (0, 2 * r.n + 1 - len(x))) for x in stack]
                arrays[name + key] = np.array(stack)
        arrays[name + "shift"] = np.array(shifts)

    cut = len(r.raw)
    save("", r.raw, r.truth, r.shift)
    row["alignment"] = max(float(np.linalg.norm(t[1])) for t in r.truth)
    if "J" in model:
        row.update(
            estimate={
                k: model[k]
                for k in (
                    "theta",
                    "p",
                    "c",
                    "parent",
                    "holder",
                    "path",
                    "fit",
                    "second",
                    "mag",
                )
            },
            degrees=np.degrees(
                np.arccos(np.clip((model["axis"] * r.axes).sum(1), -1, 1))
            ),
        )
        initial = r.state.copy(), r.sensor.bit_generator.state, r.route, r.peak
        r.slide_at = cut
        for strategy in arms:
            if strategy == arms[1]:
                r.raw, r.truth, r.shift = r.raw[:cut], r.truth[:cut], r.shift[:cut]
                r.state, r.sensor.bit_generator.state, r.route, r.peak = initial
                r.command = np.zeros(r.n)
            ans = act(model, r.goal, r.move, strategy == arms[1])
            save(strategy + "_", r.raw[cut:], r.truth[cut:], r.shift[cut:])
            obs = np.array([t[3] for t in ans["trace"]])
            fixed = np.array([t[4] for t in ans["trace"]])
            true = np.array([t[2] for t in r.truth[cut:]])
            row[strategy] = {
                "status": ans["status"],
                "positions": true,
                "observed": obs,
                "attached": fixed,
                "shift": r.shift[cut:],
                "error": np.linalg.norm(true[-1] - r.goal),
                "peak": r.peak,
                "length": r.route,
            }
            if "reserve" in ans:
                row[strategy]["reserve"] = ans["reserve"]
    if directory:
        np.savez(Path(directory) / f"{kind}-{seed}.npz", **arrays)
    return row


if __name__ == "__main__":
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=False)
    todo = [
        (i, kind, out) for kind, (lo, n) in GROUPS.items() for i in range(lo, lo + n)
    ]
    with ProcessPoolExecutor(int(sys.argv[2])) as pool:
        data = list(pool.map(trial, todo))
    Path("recoil/scores.json").write_text(
        json.dumps(data, default=plain, allow_nan=False, separators=(",", ":")) + "\n"
    )
