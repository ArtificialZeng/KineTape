"""Frozen matched study. The controller never receives translation or the cargo position."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from catfall.motion import HZ

from .policy import ANGLE, FINAL, GUARD, deliver, discover, pivot
from .rig import Drifter

MODES = ("lift", "blend", "servo", "lag")


def cases():
    for start, n, sigma, pair in [
        (2181000, 48, 1.0e-5, True),
        (2182000, 48, 1.0e-5, False),
        (2183000, 32, 1.0e-4, True),
        (2184000, 32, 1.0e-4, False),
    ]:
        for j in range(n):
            yield start + j, sigma, pair


def xy(z):
    return [float(z.real), float(z.imag)]


def join(blocks):
    return tuple(np.concatenate(a) for a in zip(*blocks, strict=True))


def trace(blocks):
    return np.vstack(
        [
            np.column_stack((x[:, 0], cargo.real, cargo.imag))
            for _, _, x, cargo in blocks
        ]
    )


def errors(path, target, scale, angle):
    err = abs(path[:, 1] + 1j * path[:, 2] - target) / scale
    window = slice(-HZ // 4, None)
    position = float(max(err[window]))
    heading = float(max(abs(path[window, 0] - angle)))
    return {
        "error": position,
        "angle": heading,
        "ok": position <= FINAL and heading <= ANGLE,
    }


def episode(seed, kind, sigma):
    machine = Drifter(seed, kind, sigma)
    history, action = discover(machine.n, machine.goal, machine.turn, machine.move)
    cmd, obs, true, _ = join(machine.record)
    target = machine.start + machine.goal * (machine.start - machine.origin)
    scale = float(abs(machine.start - machine.origin))
    phi = float(machine.dock[2])
    row = {
        "seed": seed,
        "kind": kind,
        "sigma": sigma,
        "theta": machine.theta,
        "n": machine.n,
        "event": machine.at - 1,
        "goal": xy(machine.goal),
        "turn": machine.turn,
        "history": history,
        "state": history[-1]["state"],
        "phi": phi,
        "start": xy(machine.start),
        "center": xy(machine.origin),
        "target": xy(target),
        "radius": scale,
        "true_b": list(map(xy, machine.b)),
        "mass": machine.mass.tolist(),
        "cargo_mass": machine.load,
        "parent": machine.parent.tolist(),
        "stroke": list(map(xy, machine.v)),
        "rms": float(np.sqrt(np.mean((cmd - true[:, 1:]) ** 2))),
    }
    packet = {"obs": obs, "survey": trace(machine.record)[::20]}
    if action is not None:
        row.update(
            b=list(map(xy, action.law.cargo)),
            max_b_error=float(max(abs(action.law.cargo - machine.b))),
            delay=action.law.lag.tolist(),
            added=action.law.added,
            ratio=action.law.inertia,
        )
        first = len(machine.record)
        row["delivery"] = deliver(action, machine.tick, machine.follow)
        pre = trace(machine.record[first:])
        row["placement"] = errors(pre, target, scale, phi)
        packet["delivery"] = pre.astype("f4")
        for mode in MODES:
            sim = machine.fork()
            log, status = pivot(
                action, machine.turn, row["delivery"][-1]["to"], sim.follow, mode
            )
            path = (
                np.vstack([pre[-HZ // 4 :], trace(sim.record)])
                if sim.record
                else pre[-HZ // 4 :]
            )
            score = errors(path, target, scale, phi + machine.turn)
            peak = float(np.max(abs(path[:, 1] + 1j * path[:, 2] - target)) / scale)
            score.update(
                peak=peak,
                status=status,
                seconds=sim.tick / HZ,
                route=log,
                reads=int(sim.tick - machine.tick if mode == "servo" else len(log)),
                success=bool(row["placement"]["ok"] and score["ok"] and peak <= GUARD),
            )
            row[mode] = score
            packet[mode] = path.astype("f4")
            if mode == "servo":
                packet["feedback"] = (
                    np.concatenate([part[1][:, 0] for part in sim.record])
                    if sim.record
                    else np.array([])
                )
            if mode == "lift":
                primary = machine.record + sim.record
    else:
        primary = machine.record
    u, y, x, _ = join(primary)
    packet["refs"] = u[::20].astype("f4")
    packet["ports"] = x[::20].astype("f4")
    row["travel"] = float(abs(x[:, 1:]).max())
    return row, packet, (u, y, x)


def worker(arg):
    case, out = arg
    seed, sigma, pair = case
    result = out / f"{seed}.json"
    if result.exists():
        return json.loads(result.read_text())
    rows = []
    for kind in ("light", "heavy") if pair else ("tree",):
        row, packet, series = episode(seed, kind, sigma)
        if kind == "light":
            reference = series
        elif kind == "heavy":
            gap = {}
            for name, a, b in zip(
                ["command", "observed", "true"], reference, series, strict=True
            ):
                gap[name] = float(np.max(abs(a - b))) if a.shape == b.shape else None
            row["pair_error"] = gap
        np.savez_compressed(out / f"{seed}-{kind}.npz", **packet)
        rows.append(row)
    tmp = result.with_suffix(".part")
    tmp.write_text(json.dumps(rows, allow_nan=False, separators=(",", ":")))
    tmp.replace(result)
    return rows


def run(out, jobs):
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(jobs) as pool:
        for j, batch in enumerate(pool.map(worker, [(case, out) for case in cases()])):
            rows.extend(batch)
            if j % 10 == 9:
                print(j + 1, "draws", len(rows), "bodies", flush=True)
    (out / "scores.json").write_text(
        json.dumps(rows, separators=(",", ":"), allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--jobs", type=int, default=4)
    opt = p.parse_args()
    run(opt.out, opt.jobs)
