"""Run the unknown-mount transfer experiment. Only the evaluator sees truth."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from beam.study import clipped, score
from catfall.motion import HZ
from moor.study import trace, xy
from spindle.policy import Wait

from .plant import Pair
from .policy import act
from .probe import challenge


def trial(seed, kind, noise, layout, mode, group="regular", out=None):
    m = Pair(seed, kind, noise, layout, mode)
    frozen = []
    if group == "short":
        m.goal *= 0.1
    log = {}
    packet = {}
    result = {
        "group": group,
        "seed": seed,
        "kind": kind,
        "layout": layout,
        "mode": mode,
        "noise": noise,
        "n": m.n,
        "theta": m.theta,
        "goal": xy(m.goal),
        "turn": m.turn,
        "event_ref": m.at - 1,
        "parent_ref": m.parent.tolist(),
        "site_ref": m.site,
        "delay_ref": m.delay.tolist(),
        "other_ref": m.other,
        "policy": log,
        "score": {"success": False},
    }

    def read(u):
        assert m.tick == 0 and len(u) == 4 * HZ
        x, packet["acc"] = clipped(m, u)
        return x, packet["acc"]

    try:
        act(m.n, m.goal, m.turn, read, m.move, m.grip, log, frozen.append)
    except Wait as ex:
        result["score"]["reason"] = str(ex)
    path = trace(m.record)[m.at - 1 :]
    result.update(seconds=m.tick / HZ, exchange=m.exchange_log)
    if m.loaded:
        result.update(start=xy(m.start), phi=float(m.dock[2]))
    if "route" in log:
        result["score"] = score(path, len(path) - 2900 * log["route"], result, 0.001)
    if "commit" in log:
        z = np.array(log["stroke"])
        result.update(
            stroke_mm=float(max(abs(z[:, 0] + 1j * z[:, 1] - m.v)) * 1000),
            mass_rel=float(max(abs(np.array(log["mass"]) * m.load / m.mass - 1))),
        )
    assert len(frozen) == int("commit" in log)
    if group in ("regular", "stress", "adjacent", "opposite"):
        challenge(result, frozen[0] if frozen else None, packet)
    if out:
        np.savez_compressed(
            out / f"{group}-{seed}-{layout}-{kind}.npz",
            path=path.astype("f4"),
            cmd=np.vstack([a[0] for a in m.record]),
            obs=np.vstack([a[1] for a in m.record]).astype("f4"),
            blocks=np.array([len(a[0]) for a in m.record]),
            **packet,
        )
    return result


def group(seed, noise, mode):
    for layout in ("near", "far", "tree"):
        for kind in ("tree",) if layout == "tree" else ("light", "heavy"):
            yield seed, kind, noise, layout, mode


def cases():
    for label, start, count, noise, mode in [
        ("regular", 2281000, 40, 1, "any"),
        ("stress", 2282000, 20, 10, "any"),
        ("adjacent", 2283000, 12, 1, "adjacent"),
        ("opposite", 2284000, 12, 1, "far"),
        ("same", 2285000, 12, 1, "same"),
        ("short", 2281000, 16, 1, "any"),
    ]:
        for seed in range(start, start + count):
            for c in group(seed, noise, mode):
                if label in ("regular", "stress") or c[3] != "tree":
                    yield (*c, label)


def worker(args):
    c, out = args
    seed, kind, _, layout, _, label = c
    dest = out / f"{label}-{seed}-{layout}-{kind}.json"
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
