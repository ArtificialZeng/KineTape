"""One controller per pair. Only one machine supplies readings, even during feedback."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from beam.study import clipped, score
from catfall.motion import HZ
from moor.study import trace, xy
from spindle.policy import Wait

from .plant import Carrier
from .policy import act


def trial(seed, layout, noise, out):
    machines = [Carrier(seed, kind, noise, layout) for kind in ("light", "heavy")]
    who = int(np.random.default_rng(seed + 771199).integers(2))
    ref = machines[who]
    log = {
        "seed": seed,
        "layout": layout,
        "noise": noise,
        "source": who,
        "ratio_ref": ref.ratio,
        "n": ref.n,
        "event_ref": ref.at - 1,
        "parent_ref": ref.parent.tolist(),
        "site_ref": ref.site,
        "turn": ref.turn,
        "goal": xy(ref.goal),
        "gap": 0.0,
        "worlds": [],
    }
    packet = {}
    policy = {}
    log["policy"] = policy
    controls = []

    def read(u):
        assert not ref.tick and len(u) == 4 * HZ
        v = [clipped(m, u) for m in machines]
        log["imu_gap"] = float(abs(v[0][1] - v[1][1]).max())
        packet["acc"] = v[who][1]
        return v[who]

    def move(u):
        a = [m.move(u) for m in machines]
        log["gap"] = max(log["gap"], float(abs(a[0] - a[1]).max()))
        return a[who]

    def toggle(add):
        if not controls:
            assert add
            for m in machines:
                alt = m.fork()
                alt.record = m.record.copy()
                controls.append(alt)
        for m in machines:
            m.toggle(add)

    try:
        act(ref.n, ref.goal, ref.turn, read, move, toggle, policy)
    except Wait as ex:
        policy["reason"] = str(ex)
    log["seconds"] = ref.tick / HZ
    packet["cmd"] = np.vstack([v[0] for v in ref.record])
    packet["obs"] = np.vstack([v[1] for v in ref.record]).astype("f4")
    packet["blocks"] = np.array([len(v[0]) for v in ref.record])
    for j, m in enumerate(machines):
        r = {
            "theta": m.theta,
            "fraction_AB": m.ratio * m.theta,
            "kind": m.kind,
            "extra_kg": float(m.extra),
            "events": m.switches,
            "active": {"success": False},
            "off": {"success": False},
        }
        log["worlds"].append(r)
        if not m.loaded:
            continue
        r.update(start=xy(m.start), phi=float(m.dock[2]))
        for key in ("active", "off"):
            obj = m
            if key == "off":
                if not controls:
                    continue
                obj = controls[j]
                if ref.tick > obj.tick:
                    obj.move(packet["cmd"][obj.tick :])
            path = trace(obj.record)[m.at - 1 :]
            packet[key + str(j)] = path.astype("f4")
            if "route" in policy:
                r[key] = score(
                    path,
                    len(path) - 2900 * policy["route"],
                    dict(r, goal=log["goal"], turn=ref.turn),
                    0.001,
                )
        if "route" in policy:
            assert np.array_equal(packet["cmd"], np.vstack([v[0] for v in m.record]))
            assert len(m.switches) == 2 * len(policy["pulses"])
    np.savez_compressed(out / f"{seed}-{layout}.npz", **packet)
    return log


def cases():
    for start, n, noise in [(2261000, 24, 1), (2263000, 12, 10)]:
        for j in range(n):
            yield start + j, noise


def group(seed, noise, out):
    return [trial(seed, layout, noise, out) for layout in ("near", "far")]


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
