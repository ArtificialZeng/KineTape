"""Collect the last three dynamics samples during the first goal-directed reach."""

import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from glide.audit import reference
from glide.drive import DT, LIMIT
from nameless.models import SOURCES
from stranger.batch import dump
from stranger.policy import targets

from .bench import Scene, check, wave_for
from .identify import discover
from .ten import finish

SLOW = 1.6
PREFIX = [256, 384, 768, 960, 1280, 1600, 1984]
LATE = [2204, 2524, 2864]


def infer(packet):
    q = packet["measurements"][:7, 0]
    views = np.stack([np.zeros_like(q[0]), q[2], q[6]])
    body, ids, tip, *_ = discover(
        [packet[f"cloud{i}"] for i in range(3)], views, int(packet["target"]), 0.0
    )
    end = targets(body, np.array([tip]), packet["goal"][None], q[6])
    return body, ids, tip, end


def trial(root, i, seed, *, scene=None):
    b = Scene(root, i, seed, 0.0) if scene is None else scene
    row = {
        "seed": seed,
        "name": list(SOURCES)[i],
        "n": b.n,
        "passed": False,
        "start": b.start,
    }
    packet = {"goal": b.goal}
    wave = wave_for(b.n, np.random.default_rng(231 * seed))
    kick = np.random.default_rng(538 * seed)
    truth = []
    samples = []
    end = None
    try:
        for tick in range(LATE[-1] + 1):
            t = tick * DT / SLOW
            p, r = wave(t)
            phase = min(1.0, t / 0.22)
            scale = phase**2 * (3 - 2 * phase)
            rate = 6 * phase * (1 - phase) / 0.22
            ref = scale * p
            speed = (rate * p + scale * r) / SLOW
            if tick > PREFIX[-1]:
                z = (tick - PREFIX[-1]) / (LATE[-1] - PREFIX[-1])
                weight = 0.73 * z * z * (3 - 2 * z)
                slope = 0.73 * 6 * z * (1 - z) / ((LATE[-1] - PREFIX[-1]) * DT)
                speed = (1 - weight) * speed + slope * (end - ref)
                ref = (1 - weight) * ref + weight * end
            q, v = b.qv()
            if tick in (0, PREFIX[2], PREFIX[6]):
                mj.mj_kinematics(b.m, b.d)
                (_, x), k = b.frame(0.0)
                packet[f"cloud{len(truth)}"] = x
                truth.append(k)
                if not tick:
                    packet["target"] = int(np.flatnonzero(k == b.n - 1)[0])
            u = 5300 * (ref - q) + 165 * (speed - v)
            if tick in PREFIX or tick in LATE:
                u += kick.uniform(-22, 22, b.n)
            u = np.clip(u, -LIMIT, LIMIT)
            b.step(u)
            if tick in PREFIX or tick in LATE:
                samples.append((q, v, (b.qv()[1] - v) / DT, u))
            if tick == PREFIX[-1]:
                packet["measurements"] = np.array(samples)
                body, ids, tip, end = infer(packet)
                mj.mj_kinematics(b.m, b.d)
                row.update(at_seven=b.error(), ids=ids, labels=body.labels, tip=tip)
        packet["measurements"] = np.array(samples)
        path, forces, diag = finish(body, tip, end, packet)
        mj.mj_kinematics(b.m, b.d)
        matched, tree = check(b, body, ids, truth)
        row.update(**diag, remaining=b.error(), points=matched, tree=tree, endpoint=end)
        if (
            diag["ik"] > 0.0003
            or diag["peak_q"] > 0.90
            or diag["peak"] > LIMIT
            or not np.isfinite(forces).all()
        ):
            row["stop"] = "path limit"
        else:
            arrival, hold, drift = b.run(forces, path)
            error = float(np.max(abs(reference(b, path) - forces)))
            row.update(
                hold=hold,
                arrival=arrival,
                drift=drift,
                maximum=error,
                stop="open-loop",
                passed=bool(matched and tree and hold <= 0.002 and error <= 0.055),
            )
    except (ValueError, RuntimeError) as e:
        row["stop"] = str(e)
    row.update(trace=b.trace, seconds=b.ticks * DT, work=b.work)
    return row, packet


if __name__ == "__main__":
    src, dest = map(Path, sys.argv[1:])
    (dest / "approach").mkdir(exist_ok=True, parents=True)
    with (dest / "approach.jsonl").open("w") as f:
        for i in range(8):
            for j in range(4):
                seed = 100000 + 4 * i + j
                r, p = trial(src, i, seed)
                np.savez_compressed(dest / "approach" / str(seed), **p)
                print(dump(r), file=f, flush=True)
                print(
                    seed,
                    r["stop"],
                    r["passed"],
                    r.get("maximum"),
                    r.get("hold"),
                    flush=True,
                )
