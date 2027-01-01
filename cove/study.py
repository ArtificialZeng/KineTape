"""End-to-end MuJoCo evaluator. All post-capture frames count, including identification."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from catfall.motion import HZ
from moor.study import join, trace, xy
from sounding.plant import Robot
from sounding.study import checks
from spindle.policy import Wait

from .identify import LIMIT
from .policy import TUBE, observe_body, perform

MODES = ("guided", "plain", "line", "corner", "frozen")


def corridor(path, start, goal):
    z = (path[:, 1] + 1j * path[:, 2] - start) / goal
    return abs(goal) * abs(z - np.clip(z.real, 0.0, 1.0))


def score(path, split, r):
    start, goal = complex(*r["start"]), complex(*r["goal"])
    before, after = path[:split], path[split - HZ // 4 :]
    deposit = checks(before, start + goal, r["phi"])
    turn = checks(after, start + goal, r["phi"] + r["turn"])
    tube = float(max(corridor(path, start, goal)))
    motion = deposit["ok"] and turn["ok"] and turn["peak"] <= 0.002
    return {
        "split": split,
        "placement": deposit,
        "turn": turn,
        "tube": tube,
        "motion": bool(motion),
        "success": bool(motion and tube <= TUBE),
    }


def simulate(seed, kind, where, noise, modes=MODES):
    m = Robot(seed, kind, noise, where, range_sd=0.004)
    # Draw all instrumentation errors independently of the chosen sensor site.
    rng = np.random.default_rng(seed + 3307)
    m.bias = 0.3 * complex(*rng.normal(size=2))
    m.range_error = 0.004 * rng.normal()
    readings = []

    def observe(cmd):
        obs, a = m.observe(cmd)
        acc = np.clip(a.real, -LIMIT, LIMIT) + 1j * np.clip(a.imag, -LIMIT, LIMIT)
        readings.append(acc)
        return obs, acc

    row = {
        "seed": seed,
        "kind": kind,
        "layout": where,
        "noise": noise,
        "n": m.n,
        "theta": m.theta,
        "goal": xy(m.goal),
        "turn": m.turn,
        "site_ref": m.site,
        "true_parent": m.parent.tolist(),
        "history": [],
        "event": m.at - 1,
    }
    try:
        state = observe_body(m.n, m.goal, observe, row)
        row.update(
            decision="go",
            delta=xy(state.updated.body.delta),
            b=list(map(xy, state.updated.law.cargo)),
            needs_range=state.updated.body.h is None,
        )
    except Wait as ex:
        row.update(decision=str(ex))
        state = None
    cmd, obs, _, _ = join(m.record)
    acc = np.concatenate(readings)
    packet = {"obs": obs, "acc": acc, "reference": cmd[::20].astype("f4")}
    row.update(
        clips=int(np.count_nonzero(np.maximum(abs(acc.real), abs(acc.imag)) >= LIMIT)),
        frames=len(acc),
        discovery=m.tick / HZ,
    )
    if m.loaded:
        path = trace(m.record)[m.at - 1 :]
        row.update(
            start=xy(m.start),
            phi=float(m.dock[2]),
            early=float(max(corridor(path, m.start, m.goal))),
        )
        packet["early"] = path.astype("f4")
    if state is None:
        return row, packet
    if state.updated.body.h is not None:
        modes = tuple(mode for mode in modes if mode in ("guided", "frozen"))
    for mode in modes:
        sim = m.fork()
        result = {"success": False, "motion": False}
        row[mode] = result

        def ping(sim=sim, result=result):
            result["query_frame"] = sim.tick - sim.at
            return sim.ping()

        try:
            perform(state, m.goal, m.turn, mode, sim.move, ping, sim.follow, result)
            extension = trace(sim.record)
            steps = int(7.25 * HZ) * len(result["route"])
            full = np.vstack((path, extension))
            result.update(score(full, len(full) - steps, row))
            result.update(seconds=sim.tick / HZ)
            if sim.queries:
                r = result["query_frame"]
                point = complex(*full[r, 1:]) - m.start
                result.update(
                    progress=float((point / m.goal).real),
                    deviation=float(abs((point / m.goal).imag) * abs(m.goal)),
                )
        except Wait as ex:
            result.update(status=str(ex))
        result["queries"] = sim.queries
        if sim.record:
            packet[mode] = trace(sim.record).astype("f4")
            if "tube" not in result:
                partial = np.vstack((path, trace(sim.record)))
                result["partial_tube"] = float(max(corridor(partial, m.start, m.goal)))
            if mode == "guided":
                packet["refs"] = join(sim.record)[0][::20].astype("f4")
        if "h" in result:
            b = state.first if mode == "frozen" else state.updated
            h = result["h"]
            v, mass = b.body.physical(b.law.cargo, h)
            result.update(
                theta_error=float(abs(1 / (1 + h) - m.theta)),
                stroke_error=float(max(abs(v - m.v))),
                mass_error=float(max(abs(mass - m.mass / m.load))),
            )
    return row, packet


def cases():
    for first, count, noise in [(2201000, 32, 1), (2203000, 20, 10)]:
        for j in range(count):
            for kind in ("light", "heavy"):
                yield first + j, kind, "far", noise
            yield first + 1000 + j, "tree", "any", noise
            yield first + 500 + j, "light" if j % 2 == 0 else "heavy", "side", noise


def name(r):
    return f"{r['seed']}-{r['kind']}"


def worker(task):
    case, out = task
    file = out / f"{case[0]}-{case[1]}.json"
    if file.exists():
        return json.loads(file.read_text())
    row, packet = simulate(*case)
    np.savez_compressed(out / (name(row) + ".npz"), **packet)
    partial = file.with_suffix(".tmp")
    partial.write_text(json.dumps(row, allow_nan=False, separators=(",", ":")))
    partial.replace(file)
    return row


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("--jobs", type=int, default=4)
    args = cli.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(args.jobs) as pool:
        for i, r in enumerate(pool.map(worker, [(case, args.out) for case in cases()])):
            rows.append(r)
            if (i + 1) % 16 == 0:
                print(i + 1, flush=True)
    (args.out / "scores.json").write_text(
        json.dumps(rows, separators=(",", ":"), allow_nan=False) + "\n"
    )
