"""Run one closed-loop controller on each unknown machine. Truth stays here."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from ballast.report import rows
from beam.study import clipped, score
from catfall.motion import HZ
from moor.study import trace, xy
from spindle.policy import Wait

from .plant import Station
from .policy import WINDOW, act, cover


def trial(seed, kind, noise, layout, kg, group, out):
    m = Station(seed, kind, noise, layout, kg)
    if group == "early":
        m.at = int(4.6 * HZ)
    log = {}
    packet = {}
    result = {
        "seed": seed,
        "kind": kind,
        "layout": layout,
        "group": group,
        "noise": noise,
        "kg": kg,
        "n": m.n,
        "theta": m.theta,
        "theta_a": kg / (kg + m.mass.sum()),
        "goal": xy(m.goal),
        "turn": m.turn,
        "event_ref": m.at - 1,
        "parent_ref": m.parent.tolist(),
        "site_ref": m.site,
        "delay_ref": m.delay.tolist(),
        "policy": log,
        "score": {"success": False},
    }

    def read(u):
        assert m.tick == 0 and len(u) == 4 * HZ
        x, packet["acc"] = clipped(m, u)
        return x, packet["acc"]

    coast = None

    def move(u):
        nonlocal coast
        x = m.move(u)
        if m.tick == 4 * HZ + 80:
            coast = m.fork()
            coast.move(np.zeros((WINDOW[1] + 1 - m.tick, m.n)))
        return x

    try:
        act(m.n, m.goal, m.turn, read, move, m.exchange, log)
    except Wait as ex:
        result["score"]["reason"] = str(ex)
    path = trace(m.record)[m.at - 1 :]
    result.update(seconds=m.tick / HZ, events=m.events)
    if m.loaded:
        result.update(start=xy(m.start), phi=float(m.dock[2]))
    if coast is not None:
        full = np.vstack([a[2] for a in m.record])
        passive = coast.record[0][2]
        assert coast.loaded and coast.at == m.at
        start, stop = WINDOW
        packet["coast"] = passive[-(stop - start + 1) :]
        packet["active"] = full[start : stop + 1]
        for key in ("coast", "active"):
            x = packet[key]
            v = np.exp(1j * x[:, 0]) * (1 + x[:, 1:] @ m.b)
            gain = m.mass.sum() / (m.mass.sum() + m.load + kg) * abs(m.p)
            result[key] = [cover(v)[1] * gain, float(np.ptp(x[:, 0]) / 2)]
    if "route" in log:
        assert len(m.events) == 2 and m.devices[1] is m.target
        result["score"] = score(path, len(path) - 2900 * log["route"], result, 0.001)
    if out:
        np.savez_compressed(
            out / f"{seed}-{layout}-{kind}.npz",
            path=path.astype("f4"),
            cmd=np.vstack([a[0] for a in m.record]),
            obs=np.vstack([a[1] for a in m.record]).astype("f4"),
            blocks=np.array([len(a[0]) for a in m.record]),
            **packet,
        )
    return result


def receivers():
    for r in rows():
        if r["noise"] != 1:
            continue
        src, dst = r["source"], 1 - r["source"]
        yield (
            r["seed"],
            r["worlds"][dst]["kind"],
            1,
            r["layout"],
            r["worlds"][src]["extra_kg"],
            "receiver",
        )


def fresh(start, n, noise, group):
    for seed in range(start, start + n):
        kg = float(
            np.exp(np.random.default_rng(seed + 87545).uniform(np.log(0.7), np.log(8)))
        )
        for layout in ("near", "far", "tree"):
            for kind in ("tree",) if layout == "tree" else ("light", "heavy"):
                yield seed, kind, noise, layout, kg, group


def cases():
    yield from receivers()
    yield from fresh(2271000, 32, 1, "regular")
    yield from fresh(2272000, 16, 1, "early")
    yield from fresh(2273000, 20, 10, "stress")


def worker(args):
    c, out = args
    seed, kind, _, layout, *_ = c
    dest = out / f"{seed}-{layout}-{kind}.json"
    if dest.exists():
        return json.loads(dest.read_text())
    result = trial(*c, out)
    tmp = dest.with_suffix(".tmp")
    tmp.write_text(json.dumps(result, allow_nan=False, separators=(",", ":")))
    tmp.replace(dest)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    args.folder.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        results = list(pool.map(worker, [(case, args.folder) for case in cases()]))
    (args.folder / "scores.json").write_text(
        json.dumps(results, allow_nan=False, separators=(",", ":")) + "\n"
    )
