"""Paired short and long tasks with a shared history up to the first branching decision."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from screw.adapt import adapt
from screw.follow import assess as parameters
from screw.guard import screen
from screw.order import canonical, diff
from screw.plant import Rig
from screw.policy import compare, decide, motion_plan
from screw.study import native

from .action import LIMIT
from .drive import Station, transit
from .identify import bound
from .plan import assess, execute
from .slabs import Unresolved, compact


def measure(r, goal, q):
    e = diff(r.pose(q), goal)
    return np.array([0.15 * np.linalg.norm(e[:3]), np.linalg.norm(e[3:])])


def goals(r, rng):
    for _ in range(100):
        q = np.zeros(r.n)
        q[r.active] = rng.choice([-1.0, 1.0], len(r.active)) * rng.uniform(
            0.025, 0.055, len(r.active)
        )
        short = r.pose(q)
        if np.max(measure(r, short, np.zeros(r.n)) / LIMIT) > 1.5:
            return {"near": short, "far": r.goal}
    raise ValueError("no short task")


def evaluate(r, goal, hold):
    worst = np.max([measure(r, goal, q) for q in hold], axis=0)
    idle = np.setdiff1d(np.arange(r.n), r.active)
    parked = np.max(abs(hold[:, idle]), initial=0.0)
    return {
        "actual": worst,
        "parked": parked,
        "delivery": bool(np.all(worst <= LIMIT) and parked <= 0.005),
    }


def point_control(r, goal, m):
    """Earlier local-fit gate with the same first prefix, brake sensor and servo preload."""
    plan = motion_plan(m, goal)
    if plan.reason:
        return {"reason": plan.reason, "delivery": False}
    station = Station(r, plan.up)
    if len(plan.orders) > 1:
        q, u = station.read(plan.query)
        i, err = compare(plan, q, u)
    else:
        i, err = 0, np.zeros(1)
    cmd, why = decide(plan, goal, i, err)
    if cmd is None:
        return {"reason": why, "delivery": False}
    from screw.order import predict

    a = m.active
    cmd[a] += (
        predict(m, plan.orders[i : i + 1], cmd, plan.up)[0] - m.bias[a]
    ) / 14000.0
    if np.max(abs(cmd)) > 0.6:
        return {"reason": "range", "delivery": False}
    hold = station.finish(cmd)
    return {"reason": "go", **evaluate(r, goal, hold)}


def finish(r, body, plan, goal, cap, store, name):
    obs = {
        "first": plan.first,
        "up": plan.up,
        "direct": plan.direct,
        "classes": len(plan.orders),
        "delivery": False,
        "strict": False,
        "checked": False,
    }
    station = Station(r, plan.up)
    try:
        hold, ok = execute(station, body, plan, goal, cap, obs)
    except Unresolved as e:
        obs["reason"] = str(e)
        return obs
    store["hold_" + name] = hold
    obs.update(evaluate(r, goal, hold))
    obs["checked"] = ok
    obs["reason"] = "certified" if ok else "tracking"
    orders = obs["orders"]
    obs["truth_kept"] = any(
        canonical(o, r.kind) == canonical(r.active, r.kind) for o in orders
    )
    info = parameters(r, body.model)
    obs["twist_error"] = info["error"]
    obs["types"] = info["all_types"]
    obs["inside"] = bool(np.all(obs["actual"] <= obs["cover"]))
    obs["strict"] = bool(
        ok
        and obs["delivery"]
        and obs["truth_kept"]
        and len(orders) == 1
        and info["all_types"]
        and info["error"] <= 0.03
        and abs(body.model.mass / r.mass - 1) <= 0.01
        and np.linalg.norm(body.model.lever - r.lever) <= 0.001
    )
    return obs


def separate(r, seed):
    # Independent measurement noise per continuation. No policy receives a seed.
    old = r.sensor
    r.sensor = np.random.default_rng(seed)
    return old


def run(args, calibration=None):
    seed, noise, rate, dest = args
    cap = 0.003
    r = Rig(seed, noise)
    rng = np.random.default_rng(seed + 48383)
    start = rng.normal(size=3) * 0.18
    end = rng.normal(size=3) * 0.21
    tasks = goals(r, rng)
    code, X0, y = transit(r, start, np.zeros(3), 2.4, rate, False)
    row = {
        "seed": seed,
        "rate": rate,
        "cap": cap,
        "noise": noise,
        "origin": start,
        "dock": end,
        "path": [code],
        "truth": r.active,
        "kind": r.kind,
        "mass": r.mass,
        "lever": r.lever,
        "W": r.W,
        "V": r.V,
        "tasks": {
            k: {"goal": v, "initial": measure(r, v, np.zeros(r.n)), "stages": []}
            for k, v in tasks.items()
        },
    }
    store = {"X0": X0, "y": y}
    if calibration is not None:
        still = np.stack([r.measure(np.eye(3), *np.zeros((5, 3))) for _ in range(400)])
        cap = calibration(still)
        store["stationary"] = still
        row.update(cap=cap)
    pending = list(tasks)
    prior = theta = None
    X = z = None
    for j in range(3):
        code, x, d = transit(
            r, end * j / 3, end * (j + 1) / 3, 1.2, rate, True, prior, theta
        )
        row["path"].append(code)
        X = x if j == 0 else np.vstack((X, x))
        z = d if j == 0 else np.vstack((z, d))
        prior = X.T @ X / len(x)
        if j == 0:
            b = np.linalg.lstsq(X0, y, rcond=None)[0]
            point, _, _ = adapt(X0, y, b, X, z)
            screen(point, X0, y, X, z)
        arc = []
        body = None
        try:
            body = bound(X0, y, X, z, cap, arc)
            theta = body.theta
        except Unresolved as e:
            failure = str(e)
        if body is not None:
            store.update({f"s{j}_" + k: v for k, v in compact(arc).items()})
        # Neither task gets readings subsequent to its chosen stop.
        for name in pending.copy():
            goal = tasks[name]
            task = row["tasks"][name]
            channel = 31 * seed + (1 if name == "near" else 2)
            if j == 0:
                saved = separate(r, channel)
                task["point"] = point_control(r, goal, point)
                r.sensor = saved
            step = {"samples": len(z)}
            task["stages"].append(step)
            try:
                if body is None:
                    raise Unresolved(failure)
                step.update(
                    dw=body.dw, dp=body.dp, active=body.model.active, dr=body.dr
                )
                plan, more, ratio = assess(body, cap, goal)
                step.update(gap=plan.gap, ratio=ratio, direct=plan.direct, request=more)
                saved = separate(r, channel)
                if more and j < 2:
                    if j == 0:
                        task["early"] = finish(
                            r, body, plan, goal, cap, store, name + "_early"
                        )
                    r.sensor = saved
                    continue
                obs = finish(r, body, plan, goal, cap, store, name)
                r.sensor = saved
            except Unresolved as e:
                step["failure"] = str(e)
                obs = {
                    "reason": str(e),
                    "delivery": False,
                    "checked": False,
                    "strict": False,
                }
            if j == 0 and "early" not in task:
                task["early"] = {
                    "reason": obs["reason"],
                    "checked": obs["checked"],
                    "delivery": obs["delivery"],
                }
            if (
                not obs["checked"]
                and j < 2
                and "queries" not in obs
                and "first" not in obs
            ):
                continue
            task["final"] = obs
            if "queries" in obs:
                initial = np.linalg.norm(diff((r.lever, np.eye(3)), goal))
                obs["progress"] = (
                    1
                    - np.linalg.norm(diff(r.pose(obs["queries"][0]["q"]), goal))
                    / initial
                )
            pending.remove(name)
        if not pending:
            break
    if dest:
        np.savez_compressed(dest / f"{seed}.npz", **store, X=X, z=z)
    return json.loads(json.dumps(row, default=native, allow_nan=False))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("path", type=Path)
    p.add_argument("--jobs", type=int, default=4)
    out = p.parse_args()
    out.path.mkdir(parents=True, exist_ok=False)
    cases = [
        (132000 + i, 0.003 if i < 72 else 0.0015, 800, out.path) for i in range(84)
    ]
    with ProcessPoolExecutor(out.jobs) as pool:
        data = []
        for row in pool.map(run, cases):
            print(
                row["seed"],
                [
                    (len(a["stages"]), a["final"]["reason"])
                    for a in row["tasks"].values()
                ],
                flush=True,
            )
            data.append(row)
    (out.path / "scores.json").write_text(
        json.dumps(data, indent=1, allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    main()
