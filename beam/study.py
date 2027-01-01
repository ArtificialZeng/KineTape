"""MuJoCo only. The policy receives a sign on requested exposures and no XY."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from catfall.motion import HZ
from cove.identify import LIMIT
from cove.study import corridor, name
from moor.study import trace, xy
from sounding.plant import Robot
from spindle.policy import Wait

from .gate import EPS
from .learn import discover
from .policy import act

MODES = ("task", "fine", "dense", "stationary", "range", "precise")


def score(path, split, r, tol):
    c, g = complex(*r["start"]), complex(*r["goal"])
    d = abs(path[:, 1] + 1j * path[:, 2] - c - g)
    yaw = path[:, 0] - r["phi"]
    a = slice(split - 100, split)
    pos = float(d[a].max())
    angle = float(abs(yaw[a]).max())
    end = float(d[-100:].max())
    turn = float(abs(yaw[-100:] - r["turn"]).max())
    peak = float(d[split - 100 :].max())
    tube = float(corridor(path, c, g).max())
    reason = "pass"
    for test, tag in [
        (tube > 0.020, "corridor"),
        (pos > tol, "placement"),
        (angle > 0.006, "heading"),
        (end > tol, "terminal"),
        (turn > 0.006, "turn"),
        (peak > 0.002, "guard"),
    ]:
        if test:
            reason = tag
            break
    return {
        "success": reason == "pass",
        "reason": reason,
        "split": split,
        "placement": pos,
        "heading": angle,
        "final": end,
        "turn": turn,
        "peak_drift": peak,
        "tube": tube,
    }


def clipped(m, u):
    obs, a = m.observe(u)
    return obs, np.clip(a.real, -LIMIT, LIMIT) + 1j * np.clip(a.imag, -LIMIT, LIMIT)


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
    packet = {}

    def read(u):
        x, z = clipped(m, u)
        packet["obs"] = np.vstack((packet["obs"], x)) if "obs" in packet else x
        packet["acc"] = np.r_[packet["acc"], z] if "acc" in packet else z
        return x, z

    early = []

    def checkpoint(f):
        at9 = m.fork()
        at9.record = m.record.copy()
        at9.acc_rng = deepcopy(m.acc_rng)
        early.append((at9, f))

    try:
        fit = discover(m.n, m.goal, m.turn, read, row, checkpoint)
        row["decision"] = "scan" if fit.model.body.h is None else "direct"
    except Wait as exc:
        row["decision"] = str(exc)
        fit = None
    path = trace(m.record)[m.at - 1 :]
    row["prefix"] = m.tick / HZ
    if not m.loaded:
        return row, packet
    packet["early"] = path.astype("f4")
    row.update(
        start=xy(m.start),
        phi=float(m.dock[2]),
        early=float(corridor(path, m.start, m.goal).max()),
    )
    branches = []
    if fit is not None:
        if fit.model.body.h is not None:
            modes = ("task",)
        branches = [(mode, m, fit) for mode in modes]
    if early and row["prefix"] > 9:
        branches.append(("force9", *early[0]))
    row["fixed"] = (
        "shared" if early and row["prefix"] == 9 else ("fork" if early else "refused")
    )
    for mode, base, fit in branches:
        if mode == "force9":
            path = trace(base.record)[m.at - 1 :]
        sim = base.fork()
        sim.record = base.record[-1:]
        sim.acc_rng = deepcopy(base.acc_rng)
        readings = []
        tol = 0.0005 if mode == "fine" else 0.001
        log = {"success": False, "tol": tol}
        row[mode] = log
        calls = []

        def advance(u, sim=sim, readings=readings):
            x, a = clipped(sim, u)
            readings.append((x, a))
            return x, a

        def detect(axis, sim=sim, calls=calls, start=base.tick):
            _, _, xt, cargo = sim.record[-1]
            x = xt[-1:]
            v = sim.sensor(x, cargo[-1:])[0]
            distance = (cargo[-1] - v) * np.exp(-1j * x[0, 0])
            tick = sim.tick - start
            if calls:
                assert (
                    axis == calls[-1][1]
                    and tick - calls[-1][0] >= 4
                    and not calls[-1][2]
                )
            answer = bool(
                (axis.conjugate() * distance).real + offset + jitter[tick] >= 0
            )
            calls.append(
                (
                    tick,
                    axis,
                    answer,
                    float((axis.conjugate() * distance).real),
                    float(offset + jitter[tick]),
                )
            )
            return answer

        if mode == "precise":
            sim.range_error = offset + jitter[int(3.5 * HZ)]
        try:
            model = act(
                fit,
                m.goal,
                m.turn,
                tol,
                mode,
                advance,
                detect,
                sim.move,
                sim.ping,
                sim.follow,
                log,
            )
            h = log["h"]
            stroke, mass = model.body.physical(model.law.cargo, h)
            log.update(
                fraction_error=float(abs(1 / (1 + h) - m.theta)),
                stroke_error=float(max(abs(stroke - m.v))),
                mass_error=float(max(abs(mass - m.mass / m.load))),
            )
        except Wait as exc:
            log["reason"] = str(exc)
        log.update(seconds=sim.tick / HZ, queries=sim.queries, reads=len(calls))
        ext = sim.record[1:]
        if ext:
            full = np.vstack([path, trace(ext)])
            packet[mode] = full[len(path) :].astype("f4")
            if "route" in log:
                log.update(score(full, len(full) - 2900 * len(log["route"]), row, tol))
            else:
                log["tube"] = float(corridor(full, m.start, m.goal).max())
            if mode == "task":
                packet["refs"] = np.vstack([r[0] for r in ext])[::20].astype("f4")
        if calls:
            packet[mode + "_switch"] = np.array([[c[3], c[4]] for c in calls])
            assert calls[-1][0] == log["scan_ticks"]
            idx = len(path) - 1 + calls[-1][0]
            point = complex(*full[idx, 1:]) - m.start
            log.update(
                at_stop=float(abs(point - m.goal)),
                progress=float((point / m.goal).real),
                covers=bool("lo" in log and log["lo"] <= 1 / m.theta - 1 <= log["hi"]),
            )
            packet[mode + "_x"] = np.vstack([t[0] for t in readings])
            packet[mode + "_a"] = np.concatenate([t[1] for t in readings])
    return row, packet


def cases():
    for first, count, noise in [(2211000, 32, 1), (2213000, 20, 10)]:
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
