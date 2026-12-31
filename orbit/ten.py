"""A dynamic ten-snapshot test. The low-level exploration servo runs every tick."""

import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from glide.audit import reference
from glide.drive import DT, LIMIT, trajectory
from glide.dynamics import regressor
from glide.ten import leaf_fit
from nameless.models import SOURCES
from stranger.batch import dump
from stranger.policy import targets

from .bench import Scene, check, wave_for
from .identify import discover

TIMES = [160, 240, 360, 480, 600, 680, 800, 970, 1130, 1240]


def acquire(b, seed):
    wave = wave_for(b.n, np.random.default_rng(231 * seed))
    kick = np.random.default_rng(538 * seed)
    clouds = []
    truth = []
    samples = []
    for tick in range(TIMES[-1] + 1):
        t = tick * DT
        p, r = wave(t)
        phase = min(1.0, t / 0.22)
        scale = phase**2 * (3 - 2 * phase)
        rate = 6 * phase * (1 - phase) / 0.22
        q, v = b.qv()
        if tick in (0, 480, 1240):
            mj.mj_kinematics(b.m, b.d)
            (_, x), k = b.frame(0.0)
            clouds.append(x)
            truth.append(k)
        u = 5300 * (scale * p - q) + 165 * (rate * p + scale * r - v)
        if tick in TIMES:
            u += kick.uniform(-22, 22, b.n)
        u = np.clip(u, -LIMIT, LIMIT)
        b.step(u)
        if tick in TIMES:
            a = (b.qv()[1] - v) / DT
            samples.append((q, v, a, u))
    mj.mj_kinematics(b.m, b.d)
    target = int(np.flatnonzero(truth[0] == b.n - 1)[0])
    return {
        "measurements": np.asarray(samples),
        "target": target,
        "goal": b.goal,
        **{f"cloud{i}": c for i, c in enumerate(clouds)},
    }, truth


def program(packet):
    q, v, a, _u = np.asarray(packet["measurements"]).transpose(1, 0, 2)
    q0 = np.zeros_like(q[0])
    views = np.stack([q0, q[TIMES.index(480)], q[-1]])
    body, ids, tip, *_ = discover(
        [packet[f"cloud{i}"] for i in range(3)], views, int(packet["target"]), 0.0
    )
    now = q[-1] + DT * (v[-1] + DT * a[-1])
    end = targets(body, np.array([tip]), np.asarray(packet["goal"])[None], now)
    path, forces, diag = finish(body, tip, end, packet)
    return body, ids, path, forces, diag


def finish(body, tip, end, packet):
    q, v, a, u = np.asarray(packet["measurements"]).transpose(1, 0, 2)
    X = regressor(body, q, v, a)
    theta, ranks, sv = leaf_fit(body, X, u)
    # The last observed step is part of exploration. The next state follows
    # directly from its measured acceleration and the semi-implicit update.
    speed = v[-1] + DT * a[-1]
    now = q[-1] + DT * speed
    for order in (3, 5, 8, 12, 18, 24):
        path = trajectory(now, speed, end, order=order)
        forces = regressor(body, *path) @ theta
        if np.max(abs(path[0])) <= 0.90 and np.max(abs(forces)) <= LIMIT:
            break
    diag = {
        "order": order,
        "fit": float(np.max(abs(X @ theta - u))),
        "ranks": ranks,
        "min_sv": sv,
        "ik": float(np.linalg.norm(body.forward(end)[0][tip] - packet["goal"])),
        "peak_q": float(np.max(abs(path[0]))),
        "peak": float(np.max(abs(forces))),
    }
    return path, forces, diag


def trial(root, i, seed):
    b = Scene(root, i, seed, 0.0)
    row = {"seed": seed, "name": list(SOURCES)[i], "n": b.n, "passed": False}
    packet = None
    try:
        packet, truth = acquire(b, seed)
        body, ids, path, forces, diag = program(packet)
        ok, graph = check(b, body, ids, truth)
        row.update(**diag, points=ok, tree=graph, remaining=b.error())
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
                passed=bool(graph and ok and hold <= 0.002 and error <= 0.055),
            )
    except (ValueError, RuntimeError) as e:
        row["stop"] = str(e)
    return row, packet


if __name__ == "__main__":
    root = Path(sys.argv[1])
    dest = Path(sys.argv[2])
    (dest / "ten").mkdir(exist_ok=True, parents=True)
    with (dest / "ten.jsonl").open("w") as f:
        for i in range(len(SOURCES)):
            for j in range(4):
                seed = 99000 + i * 4 + j
                r, packet = trial(root, i, seed)
                if packet is not None:
                    np.savez_compressed(dest / "ten" / str(seed), **packet)
                print(dump(r), file=f, flush=True)
                print(
                    seed,
                    r["stop"],
                    r["passed"],
                    r.get("maximum"),
                    r.get("hold"),
                    flush=True,
                )
