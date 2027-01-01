"""Paired first delivery, branching after the first 600 ms under load."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .load import solve
from .plant import Stream
from .policy import body, deliver, install, reserve

GROUPS = {
    "primary": (2331000, 96),
    "noise": (2332000, 40),
    "fixed": (2333000, 24),
    "nine": (2334000, 24),
    "serial": (2335000, 16),
}


def plain(x):
    if isinstance(x, (np.ndarray, np.generic)):
        return x.tolist()
    raise TypeError(type(x))


def tracefile(arrays, key, r, start):
    lengths = [len(t[1]) for t in r.log[start:]]
    arrays[key + "lengths"] = np.array(lengths)
    for j, name in enumerate(("u", "q", "att", "a"), 1):
        arrays[key + name] = np.concatenate([t[j] for t in r.log[start:]])


def trial(args):
    seed, group, out = args
    rng = np.random.default_rng(seed + 173897)
    at = int(rng.integers(70, 196))
    step = rng.uniform(0.006, 0.012)
    n = 9 if group == "nine" else 6
    r = Stream(
        seed,
        n,
        noise=0.006 if group == "noise" else 0.001,
        encoder_sd=1.0e-6,
        slide=group != "fixed",
        serial=group == "serial",
    )
    path = []
    j = r.holder
    while j != -1:
        path.insert(0, j)
        j = r.parent[j]
    row = {
        "seed": seed,
        "group": group,
        "goal": r.goal,
        "parent": r.parent,
        "theta": r.theta,
        "path": path,
        "axes": r.axes,
        "onset": at if r.flex else None,
        "step": step if r.flex else 0.0,
    }
    arrays = {}
    estimate = body(n, r.play)
    row["empty"] = r.clock
    tracefile(arrays, "empty_", r, 0)
    if estimate is not None:
        model, bias, quality = estimate
        P, c, _h, w = model
        row.update(
            predicted=P,
            center_error=np.linalg.norm(r.c - c),
            angles=np.degrees(np.arccos(np.clip((w * r.axes).sum(1), -1, 1))),
            quality=quality,
        )
        r.pickup(at, step)
        row.update(speed=r.speed, home=r.home, direction=r.direction)
        fork = []

        def play(u):
            # Restore the same observations for the common prefix.
            if not fork:
                first = r.play(u)
                fork.append(
                    (r.state.copy(), r.clock, r.sensor.bit_generator.state, first)
                )
                return first
            if repeat[0]:
                repeat[0] = False
                assert np.array_equal(r.log[1][1], u)
                return fork[0][-1]
            return r.play(u)

        for arm in ("early", "late"):
            repeat = [arm == "late"]
            if arm == "late":
                r.state, r.clock, r.sensor.bit_generator.state, _ = fork[0]
                r.log = r.log[:2]
                r.trip = r.trip[:1]
                r.command = r.log[-1][1][-1].copy()
            setup, history = install(
                model, bias, play, r.goal if arm == "early" else None
            )
            trialrow = {"history": history, "status": "load"}
            row[arm] = trialrow
            if setup is not None:
                load, _, raw, _ = setup
                status, trace = deliver(model, setup, r.goal, play, bias)
                theta = load[1]
                trialrow.update(
                    theta=theta,
                    path=load[2],
                    p_error=np.linalg.norm(load[3] - r.p),
                    axis_error=np.degrees(
                        np.arccos(np.clip(abs(r.direction @ load[4]), 0, 1))
                    )
                    if r.flex
                    else None,
                    status=status,
                    trace=trace,
                    reserve=reserve(r.log[0][2:], theta, len(raw[0]), len(trace)),
                )
            positions = np.vstack([s[1].T[1:] for s in r.trip]) - r.initial
            trialrow.update(
                position=positions[-1],
                time=len(positions) * 0.01,
                early_error=np.linalg.norm(positions[90] - r.goal),
                error=np.linalg.norm(positions[-1] - r.goal),
                peak=np.max(np.linalg.norm(positions, axis=1)),
                distance=np.linalg.norm(
                    np.diff(np.vstack((np.zeros(3), positions)), axis=0), axis=1
                ).sum(),
                trail=positions[4::5],
            )
            tracefile(arrays, arm + "_", r, 1)
            arrays[arm + "_truth"] = positions
            if arm == "early":
                # Ignore compliance on exactly the same first 910 ms.
                obs = tuple(arrays[arm + "_" + k][:455] for k in ("q", "att", "a"))
                bad, _ = solve(obs, model, False, bias)
                row["unprojected"] = [bad[1], bad[2], bad[0]]
                row["projected"] = history[1][1:4]
    if out:
        np.savez(out / f"{group}-{seed}.npz", **arrays)
    return row


if __name__ == "__main__":
    directory = Path(sys.argv[1])
    directory.mkdir(parents=True, exist_ok=False)
    jobs = [(i, g, directory) for g, (s, n) in GROUPS.items() for i in range(s, s + n)]
    with ProcessPoolExecutor(int(sys.argv[2])) as pool:
        data = list(pool.map(trial, jobs))
    Path("weave/scores.json").write_text(
        json.dumps(data, default=plain, allow_nan=False, separators=(",", ":")) + "\n"
    )
