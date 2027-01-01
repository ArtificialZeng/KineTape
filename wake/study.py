"""Matched MuJoCo study. Policy inputs and evaluator diagnostics are separate."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from beam.gate import EPS
from beam.learn import discover
from beam.study import clipped, score
from catfall.motion import HZ
from keystone.chord import REST
from keystone.policy import commit, run
from moor.study import trace, xy
from spindle.policy import Wait, ancestry

from .plant import Quartet
from .policy import act


def continuous(n, goal, turn, read, move, detect, log):
    fit = discover(n, goal, turn, read, log)
    log["decision"] = len(fit.obs)
    hist = commit(fit, goal, read, detect, log)
    log["commit"] = len(hist.obs)
    return run(hist, goal, turn, move, "chord", log)


def execute(m, r, mode, shared, packet):
    log = {"success": False}
    r[mode] = log
    rng = np.random.default_rng(m.seed + 3307)
    offset = rng.uniform(-0.75 * EPS, 0.75 * EPS)
    jitter = rng.uniform(-0.25 * EPS, 0.25 * EPS, 6 * HZ + 1)
    calls = []
    acc = []
    obs = []
    alternatives = []
    active = mode == "wake"

    def read(u):
        tick = m.tick
        x, a = clipped(m, u)
        if tick == 0:
            # Make the empty controller inputs bitwise equal in a quartet.
            base, z = shared.setdefault("empty", (x, a))
            log.update(
                empty_pose=float(abs(base - x).max()), empty_acc=float(abs(z - a).max())
            )
            assert log["empty_pose"] < 1.0e-8 and log["empty_acc"] < 0.001
            x, a = base, z
        elif active:
            assert (
                tick == log["decision"]
                and log["choice"] == "burst"
                and len(acc) == 1
                and len(u) == HZ
            )
        acc.append(a)
        obs.append(x)
        return x, a

    def move(u):
        start = m.tick
        x = m.move(u)
        if active and "decision" not in log:
            # Share only pre-decision encoder/heading readings of the matched pair.
            twin = shared.setdefault((r["layout"], start), x)
            mismatch = float(abs(x - twin).max())
            log["blank_gap"] = max(log.get("blank_gap", 0.0), mismatch)
            assert mismatch < 1e-8
            x = twin
        obs.append(x)
        return x

    def detect(axis):
        if active:
            assert len(acc) == 1 and log["choice"] == "switch"
        tick = m.tick - log["decision"]
        _, _, x, cargo = m.record[-1]
        v = m.sensor(x[-1:], cargo[-1:])[0]
        rel = (cargo[-1] - v) * np.exp(-1j * x[-1, 0])
        level = (axis.conjugate() * rel).real
        if calls:
            assert tick - calls[-1][0] >= 4 and sum(calls[-1][1:]) < 0
        err = offset + jitter[tick]
        calls.append((tick, level, err))
        return bool(level + err >= 0)

    def compare(q, cmd):
        pair = []
        for u in (np.tile(q, (REST, 1)), cmd):
            alt = m.fork()
            alt.move(u)
            pair.append(trace(alt.record))
        alternatives.append(pair)

    try:
        if active:
            k, h = act(m.n, m.goal, m.turn, read, move, detect, log, compare)
        else:
            k, h = continuous(m.n, m.goal, m.turn, read, move, detect, log)
        stroke, mass = k.body.physical(k.law.cargo, h)
        log.update(
            fraction_error=float(abs(m.theta - 1 / (1 + h))),
            stroke_error=float(max(abs(stroke - m.v))),
            mass_error=float(max(abs(mass - m.mass / m.load))),
        )
    except Wait as ex:
        log["reason"] = str(ex)
    log.update(seconds=m.tick / HZ, acc=sum(map(len, acc)), reads=len(calls))
    packet[mode + "_switch"] = np.array(calls).reshape(-1, 3)
    if active:
        packet["obs"] = np.vstack(obs)
        packet["acc"] = np.concatenate(acc)
        packet["refs"] = np.vstack([a[0] for a in m.record])[::20].astype("f4")
    if not m.loaded:
        return
    r.update(start=xy(m.start), phi=float(m.dock[2]))
    path = trace(m.record)[m.at - 1 :]
    packet[mode] = path.astype("f4")
    if "route" not in log:
        return
    log.update(score(path, len(path) - 2900 * log["route"], r, 0.001))
    if active:
        packet["alternatives"] = np.array(alternatives, dtype="f4")
        goal = m.start + m.goal
        for item, alt in zip(log["shots"], alternatives, strict=True):
            j = log["commit"] + item["tick"] - m.at
            for key, z in [
                ("before", path[j]),
                ("after", path[j + REST]),
                ("held", alt[0][-1]),
                ("projected", alt[1][-1]),
            ]:
                item[key] = xy(complex(*z[1:]) - goal)


def name(r):
    return f"{r['seed']}-{r['layout']}-{r['kind']}"


def cases():
    for first, n, noise in [(2231000, 32, 1), (2233000, 20, 10)]:
        for j in range(n):
            yield first + j, noise


def group(seed, noise, out):
    cache = {}
    rows = []
    for layout, kind in [
        ("near", "light"),
        ("near", "heavy"),
        ("far", "light"),
        ("far", "heavy"),
        ("tree", "tree"),
    ]:
        s = seed + 500 if layout == "tree" else seed
        m = Quartet(s, kind, noise, layout)
        P = ancestry(m.parent)
        on = P[m.site] if m.site >= 0 else np.zeros(m.n, dtype=bool)
        # A general tree can happen to be a chain.
        chain = int(P.sum(axis=1).max()) == m.n
        needed = (
            "switch" if on.all() else ("burst" if chain and not on.any() else "none")
        )
        r = {
            "seed": s,
            "noise": noise,
            "kind": kind,
            "layout": layout,
            "n": m.n,
            "goal": xy(m.goal),
            "turn": m.turn,
            "theta": m.theta,
            "event_ref": m.at - 1,
            "site_ref": m.site,
            "parent_ref": m.parent.tolist(),
            "delay_ref": m.delay.tolist(),
            "needed": needed,
        }
        packet = {}
        shared = cache if s == seed else {}
        execute(m, r, "wake", shared, packet)
        execute(Quartet(s, kind, noise, layout), r, "keystone", shared, packet)
        np.savez_compressed(out / (name(r) + ".npz"), **packet)
        rows.append(r)
    return rows


def worker(args):
    case, out = args
    dest = out / f"{case[0]}.json"
    if dest.exists():
        return json.loads(dest.read_text())
    data = group(*case, out)
    part = dest.with_suffix(".tmp")
    part.write_text(json.dumps(data, separators=(",", ":"), allow_nan=False))
    part.replace(dest)
    return data


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("--jobs", type=int, default=4)
    args = cli.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    records = []
    with ProcessPoolExecutor(args.jobs) as pool:
        for batch in pool.map(worker, [(case, args.out) for case in cases()]):
            records.extend(batch)
            if len(records) % 20 == 0:
                print(len(records), flush=True)
    (args.out / "scores.json").write_text(
        json.dumps(records, separators=(",", ":"), allow_nan=False) + "\n"
    )
