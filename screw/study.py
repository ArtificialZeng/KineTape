"""Run simulations and score. The policy receives no simulator handle or seed."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.distance import pdist

from .drive import Servo
from .infer import gravity_only, regressors
from .order import canonical, diff, linear, pose, predict, solve
from .plant import Rig, motion
from .policy import compare, decide, motion_plan, observe


def native(x):
    return x.tolist()


def errors(r, q):
    d = diff(r.pose(q), r.goal)
    return np.array([150 * np.linalg.norm(d[:3]), np.linalg.norm(d[3:])])


def pass_pose(e):
    return bool(e[0] <= 3.0 and e[1] <= 0.015)


def score(r, order, cmd):
    e = errors(r, cmd)
    return {"order": order, "q": cmd, "error": e, "ok": pass_pose(e)}


def run(seed, out=None, weak=False, noise=0.0001):
    r = Rig(seed, noise)
    before, after = motion(), motion(True)
    if weak:
        # A pure translation with no angular leverage, otherwise identical reach.
        for path in (before, after):
            path[0][:] = np.eye(3)
            path[4][:] = 0.0
            path[5][:] = 0.0
    X0, X = regressors(*before), regressors(*after)
    y = np.stack([r.measure(*x) for x in zip(*before)])
    stream = (r.measure(*x, q=np.zeros(r.n)) for x in zip(*after))
    m, b, z, log = observe(X0, y, X, stream)
    row = {
        "seed": seed,
        "weak": weak,
        "noise": noise,
        "kind": r.kind,
        "true_order": r.active,
        "mass": r.mass,
        "lever": r.lever,
        "W": r.W,
        "V": r.V,
        "target": r.goal,
        "log": log,
        "reason": "excitation",
        "strict": False,
        "delivery": False,
        "modes": {},
    }
    raw = {"empty": y, "loaded": z if z is not None else np.empty((0, y.shape[1]))}
    if m is not None:
        n = len(z)
        a = gravity_only(b, X[:n], z)
        plan = motion_plan(m, r.goal)
        row.update(
            model=vars(m),
            reason=plan.reason,
            classes=len(plan.orders),
            query=plan.query,
            up=plan.up,
            gap=plan.gap,
        )
        arms = r.active

        def twist_error(model):
            true = np.column_stack((r.W, r.V / 0.15))[arms]
            delta = np.column_stack((model.W, model.V / 0.15))[arms] - true
            return np.max(np.linalg.norm(delta, axis=1) / np.linalg.norm(true, axis=1))

        row.update(
            all_types=np.array_equal(m.kind, r.kind),
            path=np.array_equal(m.active, np.sort(arms)),
            twist_error=twist_error(m),
            gravity_error=twist_error(a),
            mass_error=abs(m.mass / r.mass - 1),
            lever_mm=1000 * np.linalg.norm(r.lever - m.lever),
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
                    default_gap=pdist(
                        predict(
                            m, plan.orders, 0.46 * plan.first, np.array([0.0, 0.0, 1.0])
                        )
                    ).min(),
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
                kept=sum(err <= err[best] + 0.009),
                ordered=canonical(order, r.kind) == canonical(r.active, r.kind),
            )
            if cmd is not None:
                row["modes"]["main"] = score(r, order, cmd)
                servo.drive(cmd)
                hold = servo.hold(cmd)
                raw["hold"] = hold
                e = np.stack([errors(r, x) for x in hold]).max(axis=0)
                idle = np.setdiff1d(np.arange(r.n), arms)
                parked = np.max(abs(hold[:, idle]), initial=0.0)
                row.update(
                    hold=e,
                    parked=parked,
                    peak=servo.peak,
                    delivery=pass_pose(e) and parked <= 0.005,
                )
                row["strict"] = bool(
                    row["delivery"]
                    and row["ordered"]
                    and row["all_types"]
                    and row["path"]
                    and row["twist_error"] <= 0.03
                    and row["mass_error"] <= 0.01
                    and row["lever_mm"] <= 1.0
                )
            # Counterfactual terminal kinematics. Fit every order to the goal alone.
            choices = [solve(m, p, r.goal, plan.first) for p in plan.orders]
            pick = int(np.argmin([v for _, v in choices]))
            modes = row["modes"]
            modes["best_fit"] = score(r, plan.orders[pick], choices[pick][0])
            direct = Servo(r, plan.up)
            direct.drive(choices[pick][0])
            direct_hold = direct.hold(choices[pick][0])
            raw["direct_hold"] = direct_hold
            direct_e = np.stack([errors(r, x) for x in direct_hold]).max(axis=0)
            direct_park = np.max(
                abs(direct_hold[:, np.setdiff1d(np.arange(r.n), arms)]), initial=0.0
            )
            row.update(
                direct=bool(pass_pose(direct_e) and direct_park <= 0.005),
                direct_error=direct_e,
            )
            modes["labels"] = score(r, plan.orders[0], choices[0][0])
            modes["linear"] = score(r, None, plan.first)
            modes["measured"] = score(r, order, choices[best][0])
            partial = solve(a, order, r.goal, linear(a, r.goal))[0]
            modes["slopes"] = score(r, order, partial)
            row.update(
                best_ordered=canonical(plan.orders[pick], r.kind)
                == canonical(r.active, r.kind),
                best_residual=choices[pick][1],
                predicted=pose(m, order, choices[best][0]),
            )
    if out:
        np.savez_compressed(out / f"{seed}.npz", **raw)
    return json.loads(json.dumps(row, default=native, allow_nan=False))


def launch(args):
    return run(*args)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("destination", type=Path)
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    root = args.destination
    root.mkdir(parents=True, exist_ok=False)
    cases = [(129000 + i, root, i >= 120) for i in range(132)]
    cases.extend((129200 + i, root, False, 0.001) for i in range(40))
    with ProcessPoolExecutor(args.jobs) as pool:
        data = []
        for row in pool.map(launch, cases):
            data.append(row)
            print(row["seed"], row["reason"], row["strict"], flush=True)
    (root / "scores.json").write_text(
        json.dumps(data, default=native, allow_nan=False, indent=1) + "\n"
    )


if __name__ == "__main__":
    main()
