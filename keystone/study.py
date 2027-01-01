"""MuJoCo only. The policy receives a sign on requested exposures and no XY."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from beam.gate import EPS
from beam.learn import discover
from beam.study import clipped, score
from catfall.motion import HZ
from cove.study import corridor, name
from moor.study import trace, xy
from sounding.plant import Robot
from spindle.policy import Wait

from .chord import REST
from .policy import commit, run

MODES = ("beam", "frozen", "pinv", "neutral", "chord")


def simulate(seed, kind, where, noise, modes=MODES):
    m = Robot(seed, kind, noise, where, range_sd=0.004)
    rng = np.random.default_rng(seed + 3307)
    m.bias = 0.3 * complex(*rng.normal(size=2))
    m.range_error = 0.004 * rng.normal()
    offset = rng.uniform(-0.75 * EPS, 0.75 * EPS)
    jitter = rng.uniform(-0.25 * EPS, 0.25 * EPS, 6 * HZ + 1)
    row = {
        "seed": seed,
        "kind": kind,
        "layout": where,
        "noise": noise,
        "n": m.n,
        "theta": m.theta,
        "event_ref": m.at - 1,
        "site_ref": m.site,
        "parent_ref": m.parent.tolist(),
        "goal": xy(m.goal),
        "turn": m.turn,
    }
    calls = []
    packet = {}

    def read(u):
        x, z = clipped(m, u)
        packet["obs"] = np.vstack((packet["obs"], x)) if "obs" in packet else x
        packet["acc"] = np.r_[packet["acc"], z] if "acc" in packet else z
        return x, z

    try:
        fit = discover(m.n, m.goal, m.turn, read, row)
        row["decision"] = "scan" if fit.model.body.h is None else "direct"
        row["prefix"] = m.tick / HZ

        def detect(axis):
            _, _, x, cargo = m.record[-1]
            v = m.sensor(x[-1:], cargo[-1:])[0]
            level = (axis.conjugate() * (cargo[-1] - v) * np.exp(-1j * x[-1, 0])).real
            i = m.tick - len(fit.obs)
            err = offset + jitter[i]
            calls.append((i, level, err))
            return bool(level + err >= 0)

        hist = commit(fit, m.goal, read, detect, row)
    except Wait as ex:
        row["refusal"] = str(ex)
        hist = None
    row.update(reads=len(calls), commit=m.tick)
    packet["switch"] = np.array(calls).reshape(-1, 3)
    if not m.loaded:
        return row, packet
    path = trace(m.record)[m.at - 1 :]
    packet["early"] = path.astype("f4")
    row.update(
        start=xy(m.start),
        phi=float(m.dock[2]),
        early=float(corridor(path, m.start, m.goal).max()),
    )
    if hist is None:
        return row, packet
    for mode in modes:
        sim = m.fork()
        log = {"success": False}
        row[mode] = log
        passive = []

        def compare(u, sim=sim, passive=passive):
            # A held command from the same state. This branch cannot affect the attempt.
            if len(u) == REST:
                other = sim.fork()
                other.move(np.tile(sim.record[-1][0][-1], (REST, 1)))
                passive.append(trace(other.record))
            return sim.move(u)

        try:
            k, h = run(
                hist,
                m.goal,
                m.turn,
                compare if mode == "chord" else sim.move,
                mode,
                log,
            )
            stroke, mass = k.body.physical(k.law.cargo, h)
            log.update(
                fraction_error=float(abs(1 / (1 + h) - m.theta)),
                stroke_error=float(max(abs(stroke - m.v))),
                mass_error=float(max(abs(mass - m.mass / m.load))),
            )
        except Wait as ex:
            log["reason"] = str(ex)
        log.update(seconds=sim.tick / HZ)
        if sim.record:
            ext = trace(sim.record)
            full = np.vstack([path, ext])
            packet[mode] = ext.astype("f4")
            if "route" in log:
                log.update(score(full, len(full) - 2900 * log["route"], row, 0.001))
            if mode == "chord":
                packet["refs"] = np.vstack([r[0] for r in sim.record])[::20].astype(
                    "f4"
                )
                packet["post"] = np.vstack([r[1] for r in sim.record])
                packet["passive"] = np.array(passive, dtype="f4")
                for item, control in zip(log["shots"], passive, strict=True):
                    item["held"] = xy(complex(*control[-1, 1:]) - m.start - m.goal)
                    item["held_yaw"] = float(control[-1, 0])

                    j = item["tick"] - 1
                    item["actual"] = xy(complex(*ext[j, 1:]) - m.start - m.goal)
                    item["after"] = xy(complex(*ext[j + REST, 1:]) - m.start - m.goal)
                    item["rotation"] = float(ext[j + REST, 0] - ext[j, 0])
    return row, packet


def cases():
    for first, count, noise in [(2221000, 32, 1), (2223000, 20, 10)]:
        for j in range(count):
            for kind in ("light", "heavy"):
                yield first + j, kind, "far", noise
            yield first + 1000 + j, "tree", "any", noise
            yield first + 500 + j, "light" if j % 2 == 0 else "heavy", "side", noise


def worker(task):
    case, out = task
    dest = out / f"{case[0]}-{case[1]}.json"
    if dest.exists():
        return json.loads(dest.read_text())
    row, packet = simulate(*case)
    np.savez_compressed(out / (name(row) + ".npz"), **packet)
    part = dest.with_suffix(".tmp")
    part.write_text(json.dumps(row, allow_nan=False, separators=(",", ":")))
    part.replace(dest)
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
