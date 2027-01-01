"""Fresh matched test of calibration after pickup, before the first decision."""

import copy
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from fingertip.bench import ARMS, ERRORS
from fulcrum.motion import leg, window
from glide.dynamics import regressor
from nameless.models import SOURCES
from stranger.batch import dump
from sweep.weak import Windowed, difference
from tray.policy import locate

from .bench import finish, reachable
from .calibration import correct
from .design import choose, tilt
from .pickup import pickup
from .plant import Sphere
from .sense import effort, inertia, observe

METHODS = ("original", "recent", "joint")


def revise(kind, body, ix, off, p):
    if kind == "joint":
        body = correct(body, ix, off, p)
    law = Windowed(body, p["approach_q"][680:, ix], p["approach_u"][680:, ix])
    G = regressor(body, *difference(p["tare_q"]))
    w = np.sin(np.pi * (np.arange(len(G)) + 0.5) / len(G)) ** 4
    tare = (w / w.sum()) @ (p["tare_u"][1:] - G @ law.theta)
    first = locate(body, body.n, law.theta, p["loaded_q"], p["loaded_u"] - tare)
    return law, first


def move(s, law, first, d, packet, common):
    a = s.b
    ix, off = a.ix, d["off"]
    d.update(estimate=first.mass, local=first.local)
    c = d["c"] = inertia(law.body, common["approach_q"], common["approach_u"], ix, off)
    bias = effort(common["empty_u"], off)
    observations = []
    for j in range(3):
        q, u = window(s)
        packet[f"q{j}"], packet[f"u{j}"] = q, u
        h, y = observe(law.body, bias, ix, off, q, u)
        observations.append((h, y))
        policy = choose(c, first, a.p.angle, observations)
        d["reads"].append(dict(h=h, y=y, **policy))
        if policy["enough"]:
            break
        if j == 2:
            raise ValueError("uncertain transmission")
        up = tilt(c, first, observations, policy)
        goal = a.p.goal + (0.30, 0.54)[j] * (a.destination - a.p.goal)
        up = reachable(law.body, s.q[-1], goal, up)
        d["reads"][-1]["up"] = up
        leg(s, law, first, goal, up, 0.60, 0.90)
    d["drift"] = np.max(
        np.abs(np.array(a.allq[a.load_start :])[:, a.hide] - a.rest[a.hide])
    )
    finish(s, law, first, d, packet, "ordered", policy)


def trial(root, i, seed, folder):
    d = {"seed": seed, "source": list(SOURCES)[i], "policies": {}}
    p = {}
    try:
        b = Sphere(root, i, seed)
        d.update(
            goal=b.goal,
            destination=b.destination,
            turn=b.angle,
            parallel=b.parallel,
            n=b.n,
            path=b.port[: b.spine],
            mass=b.mass,
            chain=b.chain,
            axes=b.axis[b.chain],
        )
        s, original, initial = pickup(b, seed, d, p)
        for method in METHODS:
            e = d["policies"][method] = {"off": d["off"], "branches": {}, "reads": []}
            packet = {}
            try:
                law, first = (
                    (original, initial)
                    if method == "original"
                    else revise(method, original.body, d["ports"], d["off"], p)
                )
                move(copy.deepcopy(s), law, first, e, packet, p)
            except ERRORS as exc:
                e["failure"] = str(exc)
            p.update({method + "_" + k: v for k, v in packet.items()})
    except ERRORS as exc:
        d["failure"] = str(exc)
    (folder / f"{seed}.json").write_text(dump(d) + "\n")
    np.savez_compressed(folder / f"{seed}.npz", **p)
    return d


def job(args):
    d = trial(*args)
    print(
        d["seed"],
        d.get("failure", ""),
        [
            (
                k,
                len(p["reads"]),
                p.get("failure", ""),
                round(
                    p["branches"].get("ordered", {}).get("orientation", -1) * 1000, 2
                ),
            )
            for k, p in d["policies"].items()
        ],
        flush=True,
    )


if __name__ == "__main__":
    root, folder = map(Path, sys.argv[1:3])
    folder.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=3) as pool:
        list(
            pool.map(
                job,
                [(root, i, 118000 + 5 * i + j, folder) for i in ARMS for j in range(5)],
            )
        )
