"""Post hoc action control. Rewire the archived waypoints without refitting Direct."""

import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from fingertip.bench import ERRORS, Table, acquire, finish
from glide.drive import DT
from nameless.models import SOURCES
from stranger.batch import dump

from .bench import CHECKS
from .flow import segment, update
from .score import load


def run(inputs):
    r, root, folder = inputs
    seed = r["seed"]
    b = Table(root, list(SOURCES).index(r["source"]), seed)
    b.goal = np.asarray(r["goal"])
    b.destination = np.asarray(r["destination"])
    assert np.array_equal(b.port, r["truth"]) and b.mass == r["mass"]
    with np.load(folder / f"{seed}-direct.npz") as packet:
        planned = packet["commands"]
    # One nonidentity cyclic permutation under random relabeling. No fixed port.
    perm = np.random.default_rng(81 * seed).permutation(b.n)
    wiring = np.roll(perm, 1)[np.argsort(perm)]
    commands = planned[:, wiring]
    rng = np.random.default_rng(7267 * seed)
    frames = [b.raw()[b.target] + rng.uniform(-5e-5, 5e-5, 3)]
    xyz = [b.raw()[b.target].copy()]
    attempts = []
    out = {
        "seed": seed,
        "wiring": wiring,
        "attempts": attempts,
        "graph": False,
        "delivery": False,
        "passed": False,
    }
    saved = {}
    start = np.zeros(b.n)
    prev = state = None
    try:
        for tick, end in enumerate(commands, 1):
            action = segment(start, end, b.ticks * DT, 0.08)
            for _ in range(4):
                acquire(b, frames, rng, action, 1)
                xyz.append(b.raw()[b.target].copy())
            start = end
            if tick in CHECKS:
                try:
                    state = update(
                        np.asarray(b.positions),
                        np.asarray(b.efforts),
                        np.asarray(frames),
                        b.goal.copy(),
                        b.destination.copy(),
                        prev,
                    )
                    m, law, diag, prev, _ = state
                    attempts.append({**diag, "tick": tick})
                except ERRORS as error:
                    attempts.append(
                        {"tick": tick, "failure": str(error), "ready": False}
                    )
                    prev = state = None
    except ERRORS as error:
        out["failure"] = str(error)
        state = None
    xyz = np.asarray(xyz)
    q, u = np.asarray(b.positions), np.asarray(b.efforts)
    out.update(
        tip=xyz,
        ticks=b.ticks,
        tip_path=np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum(),
        positive_work=np.maximum(u * np.diff(q, axis=0), 0).sum(),
        median_distance=np.median(np.linalg.norm(xyz - b.goal, axis=1)),
        port_travel=abs(np.diff(q, axis=0)).sum(),
    )
    saved.update(
        q=q,
        u=u,
        tip=frames,
        commands=commands,
        pickup=b.goal,
        destination=b.destination,
    )
    if state is not None:
        out.update(
            graph=bool(np.array_equal(m.motors, b.port)),
            home=m.start.p[-1],
            w=m.w,
            v=m.v,
            order=m.motors,
        )
        try:
            finish(b, m, law, out, saved)
        except ERRORS as error:
            out["failure"] = str(error)
    out["forced"] = bool(
        out["passed"] and abs(out["estimate"] - b.mass) <= 0.05 * b.mass
    )
    np.savez_compressed(folder / f"{seed}-shuffle.npz", **saved)
    (folder / f"{seed}-shuffle.json").write_text(dump(out) + "\n")
    print(seed, out["forced"], out["tip_path"], flush=True)


if __name__ == "__main__":
    root, folder = map(Path, sys.argv[1:3])
    with ProcessPoolExecutor(max_workers=3) as pool:
        list(pool.map(run, [(r, root, folder) for r in load()]))
