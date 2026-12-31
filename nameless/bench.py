"""External free-space test with independently permuted, occluded point sets."""

import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist
from scipy.spatial.transform import Rotation

from moment.arena import worst_direction
from moment.compact import chart, fit
from stranger.batch import dump
from stranger.policy import targets
from stranger.sense import detect
from stranger.sim import unit

from .cloud import register
from .models import SOURCES, Rig


def policy(home, clouds, coordinates, efforts, up, target, goal, rho):
    first, frames, tips, groups, assign, lim = register(
        home, clouds, coordinates, efforts, [target], rho
    )
    body, _stats = detect(first, frames, lim)
    if body is None:
        raise ValueError("edge or motor ambiguity")
    theta, sv = fit(body, list(zip(coordinates, up, efforts, strict=True)))
    q = targets(body, tips, goal[None], coordinates[-1])
    F = chart(body, q, theta)
    return body, groups, assign, q, F, sv


def trial(path, name, seed):
    rig = Rig(path, name, seed)
    rng = np.random.default_rng(seed * 173)
    n = rig.n
    up = Rotation.random(random_state=rng).as_matrix()
    q = rng.uniform(-0.61, 0.61, (3, n))
    home = rig.pose(np.zeros(n), up[0])[0]
    perm = rng.permutation(6 * n)
    target = int(np.flatnonzero(perm == rig.target)[0])
    goal = rig.pose(rng.uniform(-0.4, 0.4, n), up[2])[0][rig.target]
    points = []
    ids = []
    efforts = []
    for j, (x, z) in enumerate(zip(q, up, strict=True)):
        p, u = rig.pose(x, z)
        keep = rng.permutation(np.flatnonzero(rig.hidden.ravel() != j))
        ids.append(np.argsort(perm)[keep])
        points.append(p[keep])
        efforts.append(u)
    out = {
        "model": name,
        "seed": seed,
        "n": n,
        "target": target,
        "goal": goal,
        "start": float(np.linalg.norm(home[rig.target] - goal)),
    }
    for noise, label in [(0.0, "exact"), (0.000005, "micro")]:

        def blur(p, noise=noise):
            return p + unit(rng, len(p)) * rng.uniform(0, noise, (len(p), 1))

        a = blur(home[perm])
        clouds = [blur(p) for p in points]
        u = [x + rng.uniform(-noise * 40, noise * 40, n) for x in efforts]
        matches = [linear_sum_assignment(cdist(c, a))[1] for c in clouds]
        baseline = sum(int(np.sum(k == g)) for k, g in zip(matches, ids, strict=True))
        row = {"nearest": baseline, "total": 12 * n, "passed": False}
        out[label] = row
        if label == "micro":
            row["packet"] = {
                "home": a,
                "clouds": clouds,
                "coordinates": q,
                "efforts": u,
                "up": up,
                "target": target,
                "goal": goal,
                "rho": noise,
            }
        try:
            body, groups, assign, chosen, pred, sv = policy(
                a, clouds, q, u, up, target, goal, noise
            )
            mapping = {0: -1}
            for j, group in enumerate(groups, 1):
                links = set(perm[group] // 6)
                if len(links) != 1:
                    raise ValueError("mixed link")
                mapping[j] = int(next(iter(links)))
            graph = {
                (mapping[i], mapping[j], motor, k) for i, j, motor, k in body.labels
            }
            truth = {(rig.parent[j], j, int(rig.port[j]), "R") for j in range(n)}
            correct = sum(int(np.sum(k == g)) for k, g in zip(assign, ids, strict=True))
            zz, error = worst_direction(pred - rig.chart(chosen))
            f = np.r_[1.0, zz] @ pred
            p = rig.pose(chosen, zz)[0][rig.target]
            position = float(np.linalg.norm(p - goal))
            hold = rig.release(chosen, zz, f, goal)
            row.update(
                stop="released",
                graph=graph == truth,
                points=correct,
                smallest=sv,
                gain=max(abs(body.gains - abs(rig.gain))),
                position=position,
                hold=hold,
                effort=max(error),
                direction=zz,
                q=chosen,
                table=pred,
                passed=bool(
                    graph == truth
                    and correct == 12 * n
                    and hold <= 0.002
                    and max(error) <= 0.05
                ),
            )
        except (ValueError, RuntimeError) as e:
            row["stop"] = str(e)
    return out


def summarize(rows):
    summary = {}
    for key in ["exact", "micro"]:
        items = [r[key] for r in rows]
        releases = [r for r in items if r["stop"] == "released"]
        report = {
            "count": len(rows),
            "releases": len(releases),
            "graph": sum(r["graph"] for r in releases),
            "all_points": sum(r["points"] == r["total"] for r in releases),
            "nearest": sum(r["nearest"] for r in items),
            "total": sum(r["total"] for r in items),
            "passed": sum(r["passed"] for r in items),
            "reach": sum(r["position"] <= 0.002 for r in releases),
            "hold": sum(r["hold"] <= 0.002 for r in releases),
            "effort": sum(r["effort"] <= 0.05 for r in releases),
            "stops": {
                s: sum(r["stop"] == s for r in items)
                for s in sorted({r["stop"] for r in items})
            },
        }
        for metric in ("position", "hold", "effort", "gain"):
            vals = [r[metric] for r in releases]
            if vals:
                report[metric + "_stats"] = [float(np.median(vals)), float(max(vals))]
        summary[key] = report
    return summary


if __name__ == "__main__":
    src = Path(sys.argv[1])
    dest = Path(sys.argv[2])
    dest.mkdir(parents=True, exist_ok=True)
    rows = []
    for i, name in enumerate(SOURCES):
        for j in range(4):
            item = trial(src, name, 89000 + 4 * i + j)
            rows.append(item)
            print(
                item["seed"],
                name,
                item["exact"]["passed"],
                item["micro"]["stop"],
                item["micro"]["passed"],
                flush=True,
            )
    (dest / "trials.jsonl").write_text("".join(dump(r) + "\n" for r in rows))
    (dest / "summary.json").write_text(
        json.dumps(json.loads(dump(summarize(rows))), indent=2) + "\n"
    )
