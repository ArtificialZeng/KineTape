"""One physical prefix per policy. Plant variables enter scoring only."""

import copy
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from fingertip.bench import ARMS, ERRORS, Table, acquire, finish
from fingertip.policy import excitation
from glide.drive import DT
from nameless.models import SOURCES
from stranger.batch import dump

from .flow import reach, segment, update

POLICIES = ("direct", "wave", "greedy")
CHECKS = (22, 32, 42, 52)


def trial(plant, seed, method, cap, folder, *, continuation=finish):
    b = copy.deepcopy(plant)
    n = b.n
    gen = np.random.default_rng(7267 * seed)
    frames = [b.raw()[b.target] + gen.uniform(-5e-5, 5e-5, 3)]
    goal, drop = b.goal.copy(), b.destination.copy()
    true = [b.raw()[b.target].copy()]
    attempts = []
    out = {"attempts": attempts, "graph": False, "delivery": False, "passed": False}
    commands = []
    start = np.zeros(n)
    prev = sense = state = None
    fixed = excitation(n)
    packet = {}
    try:
        for tick in range(cap):
            z = np.asarray(b.positions[::40])
            p = np.asarray(frames)
            if method == "wave":
                action = fixed
                end = fixed((tick + 1) * 0.08)[0]
            else:
                end = reach(z, p, goal, drop, tick, sense, method == "greedy")
                action = segment(start, end, b.ticks * DT, 0.08)
            if tick == 0:
                # Counterfactual command only. Never applied.
                flip = 2 * p[0] - goal
                other = (
                    end
                    if method == "wave"
                    else reach(
                        z, p, flip, drop + flip - goal, tick, None, method == "greedy"
                    )
                )
                out["first_delta"] = np.linalg.norm(other - end)
            commands.append(end)
            for _ in range(4):
                acquire(b, frames, gen, action, 1)
                true.append(b.raw()[b.target].copy())
            start = end
            if sense is not None:
                sense.update(np.asarray(b.positions[::40][-4:]))
            if tick + 1 not in CHECKS:
                continue
            try:
                state = update(
                    np.asarray(b.positions),
                    np.asarray(b.efforts),
                    np.array(frames),
                    goal,
                    drop,
                    prev,
                )
                m, law, diag, prev, sense = state
                diag["tick"] = tick + 1
                attempts.append(diag)
                if method == "direct" and diag["ready"]:
                    break
            except ERRORS as error:
                attempts.append(
                    {"tick": tick + 1, "failure": str(error), "ready": False}
                )
                prev = sense = state = None
    except ERRORS as error:
        out["failure"] = str(error)
        state = None

    xyz = np.asarray(true)
    q, u = np.asarray(b.positions), np.asarray(b.efforts)
    distance = np.linalg.norm(xyz - goal, axis=1)
    out.update(
        ticks=b.ticks,
        tip=xyz,
        tip_path=float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()),
        median_distance=np.median(distance),
        last_distance=distance[-1],
        peak_distance=distance.max(),
        closer=np.mean(distance[1:] < distance[0]) if len(xyz) > 1 else 0.0,
        positive_work=np.maximum(u * np.diff(q, axis=0), 0).sum() if len(u) else 0.0,
        port_travel=np.abs(np.diff(q, axis=0)).sum(),
    )
    packet.update(
        q=q, u=u, tip=frames, commands=commands, pickup=goal, destination=drop
    )
    out["ready"] = bool(state is not None and attempts[-1]["ready"])
    if state is not None:
        # Truth quantities below are never passed to the inference routine.
        axes = plant.d.xaxis[plant.order] * plant.gain[:, None]
        seq = m.motors
        out.update(
            order=seq,
            graph=bool(np.array_equal(seq, b.port)),
            angular_error=np.linalg.norm(m.w - axes[seq], axis=1).max(),
            gain_error=np.max(abs(m.gains - abs(b.gain))),
            w=m.w,
            v=m.v,
            home=m.start.p[-1],
        )
        try:
            continuation(b, m, law, out, packet)
        except ERRORS as error:
            out["failure"] = str(error)
    out["mass_ok"] = bool(
        "estimate" in out and abs(out["estimate"] - b.mass) <= 0.05 * b.mass
    )
    out["forced"] = bool(out["passed"] and out["mass_ok"])
    out["policy"] = bool(out["forced"] and (out["ready"] or method != "direct"))
    if folder is not None:
        np.savez_compressed(folder / f"{seed}-{method}.npz", **packet)
    return out


def job(inputs):
    root, i, j, seed, folder = inputs
    row = {"seed": seed, "source": list(SOURCES)[i], "oblique": j >= 2}
    try:
        b = Table(root, i, seed)
        if j >= 2:
            rng = np.random.default_rng(6701 * seed)
            v = rng.normal(size=3)
            diff = b.destination - b.goal
            b.goal = b.homepoint + rng.uniform(0.03, 0.075) * v / np.linalg.norm(v)
            b.destination = b.goal + diff
        row.update(goal=b.goal, destination=b.destination, truth=b.port, mass=b.mass)
        cap = max(CHECKS)
        for k in POLICIES:
            d = trial(b, seed, k, cap, folder)
            row[k] = d
            if k == "direct" and d["ticks"] // 160 in CHECKS:
                cap = d["ticks"] // 160
    except ERRORS as error:
        row["failure"] = str(error)
    if folder is not None:
        (folder / f"{seed}.json").write_text(dump(row) + "\n")
    print(
        seed,
        [
            (
                k,
                row[k]["policy"],
                row[k]["graph"],
                round(row[k]["tip_path"], 2),
                row[k].get("failure", ""),
            )
            for k in POLICIES
            if k in row
        ],
        flush=True,
    )
    return row


if __name__ == "__main__":
    root, folder = map(Path, sys.argv[1:3])
    folder.mkdir(parents=True, exist_ok=True)
    jobs = [(root, i, j, 111000 + 4 * i + j, folder) for i in ARMS for j in range(4)]
    with ProcessPoolExecutor(max_workers=3) as pool:
        list(pool.map(job, jobs))
