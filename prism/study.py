"""Paired tasks, fresh matched worlds, blind controller, evaluator-only site tests."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from beam.study import clipped, score
from catfall.motion import HZ
from cove.identify import LIMIT
from cove.motion import survey
from cove.study import corridor
from moor.study import trace, xy
from spindle.policy import Wait
from wake.plant import Quartet
from wake.policy import infer
from wake.study import name

from .model import family
from .policy import deliver
from .probe import midpoint, plan, thresholds
from .sensor import sample, transmit


def sites(m):
    return [j for j in range(-1, m.n) if j != m.site]


def audit(m, obs, f, parent, bits, packet, key):
    """All possible sites at fixed actions. No data from this test enter control."""
    quality, i, w = plan(parent, obs, f)
    cuts = thresholds(f, i, bits)
    miss = []
    codes = []
    for j in sites(m) + [m.site]:
        z = sample(m, m.tick - len(obs), m.tick, j)
        code = transmit(z, w, cuts)
        codes.append(code)
        k, h = midpoint(f, bits, code)
        miss.append(float(abs(m.goal * ((1 - m.theta) * m.p / (h * k.body.delta) - 1))))
    packet[key + "_obs"] = obs
    packet[key + "_codes"] = np.array(codes)
    path = trace(m.record)[m.at - 1 :]
    return {
        "gain": float(quality),
        "errors": miss[:-1],
        "same_link": miss[-1],
        "tube": float(corridor(path, m.start, m.goal).max()),
    }


def prefix(m, r, cache, packet):
    log = r["inference"] = {}

    def read(u):
        assert not m.tick and len(u) == 4 * HZ
        x, a = clipped(m, u)
        base, z = cache.setdefault("empty", (x, a))
        log.update(
            empty_pose=float(abs(base - x).max()), empty_acc=float(abs(z - a).max())
        )
        assert log["empty_pose"] < 1e-8 and log["empty_acc"] < 0.001
        packet["acc"] = z
        return base, z

    def move(u):
        start = m.tick
        x = m.move(u)
        twin = cache.setdefault((r["layout"], start), x)
        log["gap"] = max(log.get("gap", 0.0), float(abs(x - twin).max()))
        assert log["gap"] < 1e-8
        return twin

    hist = infer(m.n, read, move, log)
    r.update(start=xy(m.start), phi=float(m.dock[2]))
    packet.update(obs=hist.obs, cmd=hist.cmds)
    f = family(hist, [])
    return hist, f


def branch(m):
    copy = m.fork()
    copy.record = m.record.copy()
    return copy


def execute(m, hist, f, r, packet, mode):
    log = r[mode]
    if mode == "short":
        m.goal *= 0.1
    tag = r["tag"]
    n = len(m.record)
    start = m.tick

    def readout(w, cuts):
        assert (
            not log["queries"]
            and m.tick - start == len(w) + 2
            and len(cuts) == 2 ** log["bits"] - 1
        )
        z = sample(m, start, m.tick, tag)
        packet.update({mode + "_z": z, mode + "_w": w, mode + "_cuts": cuts})
        log.update(
            queries=1,
            frames=len(z),
            sat=int(np.count_nonzero(np.maximum(abs(z.real), abs(z.imag)) >= LIMIT)),
        )
        return transmit(z, w, cuts)

    def move(u):
        return m.move(u)

    try:
        k, h = deliver(hist, f, m.goal, m.turn, move, readout, log)
        stroke, mass = k.body.physical(k.law.cargo, h)
        log.update(
            fraction_error=float(abs(m.theta - 1 / (1 + h))),
            stroke_error=float(max(abs(stroke - m.v))),
            mass_error=float(max(abs(mass - m.mass / m.load))),
        )
    except Wait as e:
        log["reason"] = str(e)
    log.update(seconds=m.tick / HZ)
    path = trace(m.record)[m.at - 1 :]
    packet[mode] = path.astype("f4")
    if len(m.record) > n:
        packet[mode + "_cmd"] = np.vstack([a[0] for a in m.record[n:]]).astype("f4")
        packet[mode + "_obs"] = np.vstack([a[1] for a in m.record[n:]])
    if "route" in log:
        log.update(
            score(
                path, len(path) - 2900 * log["route"], dict(r, goal=xy(m.goal)), 0.001
            )
        )


def trials(m, r, cache, packet):
    for task in ("main", "short"):
        r[task] = {"success": False, "queries": 0}
    try:
        hist, f = prefix(m, r, cache, packet)
    except Wait as e:
        for task in ("main", "short"):
            r[task]["reason"] = str(e)
        return
    main = branch(m)
    execute(main, deepcopy(hist), f, r, packet, "main")
    execute(branch(m), deepcopy(hist), f, r, packet, "short")
    if r["main"]["queries"]:
        # Use the same pre-motion estimate for both, isolating motion quality.
        bits = r["main"]["bits"]
        probe = branch(m)
        probe.record.append(main.record[len(m.record)])
        active = probe.record[-1][1]
        probe.tick += len(active)
        quiet = branch(m)
        base = survey(m.n)[4 * HZ : 4 * HZ + len(active)]
        passive = quiet.move(base)
        packet["passive_cmd"] = base
        for mode, obj, x in [("active", probe, active), ("passive", quiet, passive)]:
            try:
                r[mode] = audit(obj, x, f, hist.root.parent, bits, packet, mode)
            except Wait as ex:
                r[mode] = {"reason": str(ex)}


def cases():
    for first, n, noise in [(2241000, 32, 1), (2243000, 20, 10)]:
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
        tag = int(np.random.default_rng(s + 276541).choice(sites(m)))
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
            "tag": tag,
            "parent_ref": m.parent.tolist(),
            "delay_ref": m.delay.tolist(),
        }
        packet = {}
        trials(m, r, cache if s == seed else {}, packet)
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
