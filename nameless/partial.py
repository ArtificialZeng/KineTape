"""Three unordered clouds. Each material point is missing exactly once."""

import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from moment.arena import worst_direction
from moment.compact import chart, fit
from stranger.batch import dump
from stranger.policy import targets
from stranger.sim import unit

from .models import SOURCES, Rig
from .refine import refine
from .triangle import observe


def moves(n, rng):
    a = (rng.permutation(n) + rng.uniform(-0.10, 0.10, n) + 0.5) * (np.pi / n)
    a += rng.uniform(0, np.pi)
    a += np.pi * rng.integers(2, size=n)
    return np.stack([np.zeros(n), 0.60 * np.cos(a), 0.60 * np.sin(a)])


def solve(clouds, coordinates, efforts, up, target, goal, rho):
    clouds, coordinates, efforts, up, goal = map(
        np.asarray, (clouds, coordinates, efforts, up, goal)
    )
    body, ids, tip, kept, resid, level = observe(
        clouds, coordinates, efforts, target, rho
    )
    samples = list(zip(coordinates, up, efforts, strict=True))
    direct = None
    if rho > 0:
        rawq = targets(body, np.array([tip]), goal[None], coordinates[-1])
        rawtable = chart(body, rawq, fit(body, samples)[0])
        body, closure = refine(body, ids, clouds, coordinates)
        direct = {"q": rawq, "table": rawtable, "closure": closure}
    theta, sv = fit(body, samples)
    q = targets(body, np.array([tip]), goal[None], coordinates[-1])
    return {
        "ids": ids,
        "direct": direct,
        "tip": tip,
        "kept": kept,
        "residual": resid,
        "level": level,
        "edges": body.labels,
        "gains": body.gains,
        "smallest": sv,
        "q": q,
        "table": chart(body, q, theta),
        "estimated": body.forward(q)[0][1:],
    }


def score(rig, keep, sol):
    ids = np.asarray(sol["ids"])
    seen = np.stack([k[i] for k, i in zip(keep, ids, strict=True)])
    consistent = (
        np.array_equal(seen[0, :, :2], seen[1, :, :2])
        and np.array_equal(seen[0, :, 2:], seen[2, :, :2])
        and np.array_equal(seen[1, :, 2:], seen[2, :, 2:])
    )
    links = seen // 6
    mapping = {0: -1, **{j + 1: int(i) for j, i in enumerate(links[0, :, 0])}}
    separated = (
        np.all(links == links[0:1, :, :1]) and len(set(mapping.values())) == rig.n + 1
    )
    graph = {(mapping[i], mapping[j], m, k) for i, j, m, k in sol["edges"]}
    truth = {(rig.parent[j], j, int(rig.port[j]), "R") for j in range(rig.n)}
    return bool(consistent and separated), bool(separated and graph == truth)


def trial(path, name, seed):
    rig = Rig(path, name, seed)
    rng = np.random.default_rng(173 * seed)
    n = rig.n
    up = Rotation.random(random_state=rng).as_matrix()
    q = moves(n, rng)
    keep = [rng.permutation(np.flatnonzero(rig.hidden.ravel() != j)) for j in range(3)]
    rig.target = int(rng.choice(keep[0][keep[0] // 6 == n - 1]))
    target = int(np.flatnonzero(keep[0] == rig.target)[0])
    goal = rig.pose(rng.uniform(-0.4, 0.4, n), up[2])[0][rig.target]
    p, u = zip(*(rig.pose(x, z) for x, z in zip(q, up, strict=True)), strict=True)
    points = np.stack([a[k] for a, k in zip(p, keep, strict=True)])
    case = {
        "model": name,
        "seed": seed,
        "n": n,
        "start": float(np.linalg.norm(points[0, target] - goal)),
    }
    for noise, label in [(0.0, "exact"), (5e-6, "micro")]:
        r = unit(rng, 12 * n).reshape(3, 4 * n, 3) * rng.uniform(
            0, noise, (3, 4 * n, 1)
        )
        packet = {
            "clouds": points + r,
            "coordinates": q,
            "efforts": np.array(u) + rng.uniform(-40 * noise, 40 * noise, (3, n)),
            "up": up,
            "target": target,
            "goal": goal,
            "rho": noise,
        }
        row = case[label] = {"passed": False}
        if noise:
            row["packet"] = packet
        try:
            sol = solve(**packet)
            if noise:
                row["solution"] = sol
            matched, tree = score(rig, keep, sol)
            if noise:
                direct = sol["direct"]
                row["direct_effort"] = max(
                    worst_direction(direct["table"] - rig.chart(direct["q"]))[1]
                )
            chosen, pred = sol["q"], sol["table"]
            zz, error = worst_direction(pred - rig.chart(chosen))
            f = np.r_[1.0, zz] @ pred
            actual = rig.pose(chosen, zz)[0][rig.target]
            position = float(np.linalg.norm(actual - goal))
            hold = rig.release(chosen, zz, f, goal)
            row.update(
                stop="released",
                graph=tree,
                all_points=matched,
                gain=max(abs(sol["gains"] - abs(rig.gain))),
                position=position,
                hold=hold,
                effort=max(error),
                direction=zz,
                actual=actual,
                passed=bool(tree and matched and hold <= 0.002 and max(error) <= 0.05),
            )
        except (ValueError, RuntimeError) as e:
            row["stop"] = str(e)
    return case


def summary(rows):
    out = {}
    for label in ("exact", "micro"):
        allrows = [r[label] for r in rows]
        releases = [r for r in allrows if r["stop"] == "released"]
        part = out[label] = {
            "count": len(rows),
            "releases": len(releases),
            "stops": {
                s: sum(r["stop"] == s for r in allrows)
                for s in sorted({r["stop"] for r in allrows})
            },
            "passed": sum(r["passed"] for r in allrows),
        }
        for k in ("all_points", "graph"):
            part[k] = sum(r[k] for r in releases)
        for k, limit in [
            ("position", 0.002),
            ("hold", 0.002),
            ("effort", 0.05),
            ("gain", None),
        ]:
            vals = [r[k] for r in releases]
            if limit is not None:
                part[k] = sum(x <= limit for x in vals)
            if vals:
                part[k + "_stats"] = [float(np.median(vals)), float(max(vals))]
    return out


if __name__ == "__main__":
    root = Path(sys.argv[1])
    dest = Path(sys.argv[2])
    dest.mkdir(exist_ok=True, parents=True)
    rows = []
    with (dest / "partial.jsonl").open("w") as f:
        for i, name in enumerate(SOURCES):
            for j in range(4):
                r = trial(root, name, 90000 + 4 * i + j)
                rows.append(r)
                print(dump(r), file=f, flush=True)
                print(
                    r["seed"],
                    name,
                    r["exact"]["stop"],
                    r["micro"]["stop"],
                    r["micro"]["passed"],
                    flush=True,
                )
    (dest / "partial.json").write_text(
        json.dumps(json.loads(dump(summary(rows))), indent=2) + "\n"
    )
