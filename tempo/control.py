"""An inconsistent goal action rules out a pair. One more stroke can rule out a port."""

from itertools import combinations

import numpy as np

from .model import ETA, HALF, NOISE, Curve, distance, envelope, plan, predict

CAP = 22
STOP = np.deg2rad(0.23)


def identify(R, j, move):
    A = move([(j, -HALF)], "learn")
    B = move([(j, HALF)], "learn")
    return R.T @ A, A.T @ B, B


def classify(model, Q, rotation, x):
    # A material change disproves already-dead. An inconsistent change
    # independently disproves surviving the whole test. Both can be true.
    moved = distance(Q, rotation) > 2 * NOISE + ETA
    missed = distance(Q @ model.predict(x), rotation) > 4 * NOISE + 2 * ETA
    return moved, missed


def run(goal, send, observe, policy="infer", budget=CAP, n=6):
    curves = {}
    action = {}
    lost = set()
    excluded = set()
    debt = {}
    seen = []
    checks = 0
    R = np.eye(3)

    def move(word, tag):
        nonlocal checks
        send(word, tag)
        checks += 1
        return observe(tag)

    while checks < budget:
        available = [j for j in range(n) if j not in lost]
        pairs = [
            s
            for s in combinations(available, 2)
            if s not in excluded and set(debt).issubset(s)
        ]
        if not pairs:
            break
        if policy == "search":
            # Prefer a disjoint unused pair after an inconsistency.
            pairs.sort(key=lambda s: sum(len(set(s) & set(p)) for p in excluded))
        pair = pairs[0]
        missing = next((j for j in pair if j not in curves), None)
        if missing is not None:
            if checks + 3 > budget:
                break
            j = missing
            minus, plus, R = identify(R, j, move)
            c = curves[j] = Curve(minus, plus)
            action[j] = Curve(minus, plus, policy == "scale")
            if not c.valid:
                lost.add(j)
            seen.append(
                {
                    "kind": "learn",
                    "port": j,
                    "rate": c.rate,
                    "valid": c.valid,
                    "reads": checks,
                }
            )
            continue

        cmd = plan(action, pair, R.T @ goal, debt)
        if not cmd:
            seen.append({"kind": "no_plan", "pair": pair})
            break
        forecast = R @ predict(curves, cmd)
        estimate = R @ predict(action, cmd)
        end = move(cmd, "turn")
        debt = {}
        gap = distance(end, goal)
        surprise = distance(end, forecast)
        bound = envelope(cmd)
        event = {
            "kind": "turn",
            "pair": pair,
            "reads": checks,
            "steps": len(cmd),
            "gap": float(np.rad2deg(gap)),
            "prediction": float(np.rad2deg(distance(estimate, end))),
            "discrepancy": float(np.rad2deg(surprise)),
            "limit": float(np.rad2deg(bound)),
            "rejected": bool(surprise > bound),
        }
        seen.append(event)
        R = end
        if gap <= STOP:
            return {"steps": seen, "status": "arrived", "reads": checks}
        if surprise <= bound:
            continue

        excluded.add(pair)
        if policy == "search" or checks + 2 > budget:
            continue
        # Use the calibrated stroke predicted to help the current pointing error most.
        options = [
            (distance(R @ curves[j].predict(t), goal), j, t)
            for j in pair[:1]
            for t in (-HALF, HALF)
            if distance(np.eye(3), curves[j].predict(t)) > 0.20
        ]
        _, j, t = min(options)
        k = next(i for i in pair if i != j)
        Q = move([(j, t)], "witness")
        moved, missed = classify(curves[j], R, Q, t)
        removed = []
        if moved:
            removed.append(k)
        if missed:
            removed.append(j)
        else:
            debt[j] = t
        if not removed:
            raise ArithmeticError("Witness alternatives overlap")
        lost.update(removed)
        seen.append(
            {
                "kind": "witness",
                "port": j,
                "other": k,
                "offset": t,
                "moved": bool(moved),
                "missed": bool(missed),
                "discard": removed,
                "reads": checks,
            }
        )
        R = Q
    return {"steps": seen, "status": "unresolved", "reads": checks}
