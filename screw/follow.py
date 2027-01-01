"""Paired estimation on a shared sensor history. Drive only the adaptive variant."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .adapt import adapt
from .drive import Servo
from .infer import regressors
from .order import canonical, diff
from .plant import Rig, motion
from .policy import compare, decide, motion_plan, observe
from .study import errors, native, pass_pose


def assess(r, m):
    J = np.column_stack((r.W, r.V / 0.15))[r.active]
    pred = np.column_stack((m.W, m.V / 0.15))[r.active]
    return {
        "kind": m.kind,
        "all_types": np.array_equal(r.kind, m.kind),
        "count": np.sum(m.kind == r.kind),
        "error": np.max(np.linalg.norm(pred - J, axis=1) / np.linalg.norm(J, axis=1)),
    }


def run(args, screen=None):
    seed, noise, out = args
    r = Rig(seed, noise)
    t, u = motion(), motion(True)
    X0, X = regressors(*t), regressors(*u)
    y = np.stack([r.measure(*x) for x in zip(*t)])
    stream = (r.measure(*x, q=np.zeros(r.n)) for x in zip(*u))
    old, b, z, log = observe(X0, y, X, stream)
    row = {
        "seed": seed,
        "noise": noise,
        "kind": r.kind,
        "true_order": r.active,
        "W": r.W,
        "V": r.V,
        "mass": r.mass,
        "lever": r.lever,
        "target": r.goal,
        "log": log,
        "reason": "excitation",
        "delivery": False,
        "strict": False,
    }
    raw = {"empty": y, "loaded": z}
    if old is not None:
        m, sigma, costs = adapt(X0, y, b, X[: len(z)], z)
        if screen is not None:
            row["guard"] = screen(m, X0, y, X[: len(z)], z)
        scaled = (old.singular > 1.0e-5 * sigma * np.sqrt(3) / 0.0001).sum(axis=1)
        stats = assess(r, m)
        plan = motion_plan(m, r.goal)
        row.update(
            old=assess(r, old),
            adapted=stats,
            scaled=scaled,
            scaled_ok=np.array_equal(scaled, r.kind),
            model=vars(m),
            sigma=sigma,
            costs=costs,
            reason=plan.reason,
            classes=len(plan.orders),
            query=plan.query,
            up=plan.up,
            gap=plan.gap,
        )
        if not plan.reason:
            servo = Servo(r, plan.up)
            if len(plan.orders) > 1:
                q, u = servo.drive(plan.query)
                raw.update(q=q, u=u)
                best, err = compare(plan, q, u)
                row.update(
                    q=q,
                    u=u,
                    effort_error=err,
                    progress=1.0
                    - np.linalg.norm(diff(r.pose(q), r.goal))
                    / np.linalg.norm(diff((r.lever, np.eye(3)), r.goal)),
                )
            else:
                best, err = 0, np.zeros(1)
            order = plan.orders[best]
            cmd, row["reason"] = decide(plan, r.goal, best, err)
            row.update(
                order=order,
                ordered=canonical(order, r.kind) == canonical(r.active, r.kind),
                kept=sum(err <= err[best] + 0.009),
            )
            if cmd is not None:
                servo.drive(cmd)
                hold = raw["hold"] = servo.hold(cmd)
                e = np.stack([errors(r, x) for x in hold]).max(axis=0)
                idle = np.setdiff1d(np.arange(r.n), r.active)
                parked = np.max(abs(hold[:, idle]), initial=0.0)
                row.update(
                    cmd=cmd,
                    hold=e,
                    parked=parked,
                    peak=servo.peak,
                    delivery=pass_pose(e) and parked <= 0.005,
                )
                row["strict"] = bool(
                    row["delivery"]
                    and row["ordered"]
                    and stats["all_types"]
                    and np.array_equal(m.active, np.sort(r.active))
                    and stats["error"] <= 0.03
                    and abs(m.mass / r.mass - 1) <= 0.01
                    and np.linalg.norm(r.lever - m.lever) <= 0.001
                )
    if out:
        np.savez_compressed(out / f"{seed}.npz", **raw)
    return json.loads(json.dumps(row, default=native, allow_nan=False))


def summarize(data):
    for g in [data[:80], data[80:]]:
        print(
            "n",
            len(g),
            "strict",
            sum(x["strict"] for x in g),
            "delivery",
            sum(x["delivery"] for x in g),
            "order",
            sum(x.get("ordered", False) for x in g),
            "scaled",
            sum(x.get("scaled_ok", False) for x in g),
        )
        for key in ["old", "adapted"]:
            a = [x[key] for x in g if key in x]
            print(
                key,
                "all",
                sum(x["all_types"] for x in a),
                "ports",
                sum(x["count"] for x in a),
                "of",
                sum(len(x["kind"]) for x in g),
                "twists",
                sum(x["error"] <= 0.03 for x in a),
                "median/max",
                np.percentile([x["error"] for x in a], [50, 100]),
            )
        print("failures", [(x["seed"], x["reason"]) for x in g if not x["strict"]])


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("destination", nargs="?", type=Path)
    dest = p.parse_args().destination
    if dest:
        dest.mkdir(parents=True, exist_ok=False)
        cases = [(130000 + i, 0.001 if i < 80 else 0.003, dest) for i in range(120)]
        with ProcessPoolExecutor(4) as pool:
            rows = list(pool.map(run, cases))
        (dest / "follow.json").write_text(
            json.dumps(rows, indent=1, allow_nan=False) + "\n"
        )
    else:
        rows = json.loads(Path(__file__).with_suffix(".json").read_text())
    summarize(rows)
