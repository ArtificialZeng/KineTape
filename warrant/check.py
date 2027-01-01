"""Read archived dual witnesses. Requires NumPy/SciPy, no simulator or LP optimizer."""

import argparse
import json
from pathlib import Path

import numpy as np

from screw.order import family

from .action import LIMIT, TRACK, cost, retain
from .calibrate import halfwidth
from .identify import bound
from .slabs import expand

ROOT = Path(__file__).parent


def require(condition, why):
    if not condition:
        raise ValueError(why)


def replay(raw, n, cap, tag):
    weights = expand({k: raw[tag + k] for k in ("ix", "dual", "starts")})
    X0 = raw["X0"]
    X = raw["X"][:n]
    y = raw["y"] if "y" in raw else raw["empty"]
    z = (raw["z"] if "z" in raw else raw["loaded"])[:n]
    require(n == len(X) == len(z) and len(y) == len(X0), "prefix")
    body = bound(X0, y, X, z, cap, source=weights)
    require(next(weights, None) is None, "unused directions")
    return body


def verify(body, goal, up, action, cap, hold):
    """Check task sufficiency using only sensor information and the terminal proposal."""
    allowed = family(body.model)
    up = np.asarray(up)
    require(abs(np.linalg.norm(up) - 1) < 1.0e-10, "gravity")
    a = body.model.active
    idle = np.setdiff1d(np.arange(len(body.model.W)), a)
    for query in action.get("queries", []):
        q, u = np.asarray(query["q"]), np.asarray(query["effort"])
        mask = retain(body, allowed, q, u, up, cap)
        allowed = allowed[mask]
        require(len(allowed) > 0 and len(allowed) == query["kept"], "order set")
        require(np.all(np.asarray(query["setpoint"])[idle] == 0), "idle query")
    require(np.array_equal(allowed, action["orders"]), "lost alternative")
    desired, cmd = np.asarray(action["desired"]), np.asarray(action["cmd"])
    require(
        np.max(abs(cmd)) <= 0.6
        and np.all(cmd[idle] == 0)
        and np.all(desired[idle] == 0),
        "command",
    )
    target = tuple(np.asarray(x) for x in goal)
    cover = np.max([cost(body, o, desired, target) for o in allowed], axis=0)
    require(np.all(cover <= LIMIT), "goal")
    require(np.max(abs(cover - action["cover"])) < 2.0e-7, "reported envelope")
    require(hold.shape == (101, len(cmd)) and np.isfinite(hold).all(), "hold")
    require(np.max(abs(hold[:, a] - desired[a])) <= TRACK, "tracking")
    require(np.max(abs(hold[:, idle]), initial=0.0) <= 0.005, "idle")
    return cover


def check(folder, include="all"):
    pair = json.loads((ROOT / "twins.json").read_text())
    with np.load(folder / "twins.npz") as data:
        body = replay(data, pair["samples"][1], pair["cap"], "")
        for i, t in enumerate(pair["tasks"]):
            for j, v in enumerate(t["machines"]):
                verify(
                    body, t["target"], t["up"], v, pair["cap"], data[f"hold_{i}_{j}"]
                )
    totals = [0, 0]
    samples = []
    if include in ("all", "primary"):
        samples.extend(json.loads((ROOT / "scores.json").read_text()))
    if include in ("all", "calibrated"):
        samples.extend(json.loads((ROOT / "calibrated.json").read_text()))
    for row in samples:
        with np.load(folder / f"{row['seed']}.npz") as data:
            if "wide" in row:
                require(
                    data["stationary"].shape == (400, data["y"].shape[1]),
                    "calibration shape",
                )
                require(
                    abs(row["cap"] - halfwidth(data["stationary"])) < 1.0e-12,
                    "calibration",
                )
            else:
                require(row["cap"] == 0.003, "cap")
            cache = {}
            for name, t in row["tasks"].items():
                for suffix, obs in [("", t["final"]), ("_early", t["early"])]:
                    if not obs["checked"] or "desired" not in obs:
                        require(suffix or not obs["checked"], "missing proposal")
                        continue
                    j = 0 if suffix else len(t["stages"]) - 1
                    if j not in cache:
                        cache[j] = replay(
                            data, t["stages"][j]["samples"], row["cap"], f"s{j}_"
                        )
                    verify(
                        cache[j],
                        t["goal"],
                        obs["up"],
                        obs,
                        row["cap"],
                        data["hold_" + name + suffix],
                    )
                    totals[int(bool(suffix))] += 1
    print(
        "Verified 4 constructed holds,",
        totals[0],
        "study holds and",
        totals[1],
        "additional first-stage holds.",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("measurements", type=Path)
    parser.add_argument(
        "--include", choices=["all", "primary", "calibrated"], default="all"
    )
    args = parser.parse_args()
    check(args.measurements, args.include)
