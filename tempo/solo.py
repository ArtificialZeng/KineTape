"""One unknown live terminal. Discover its two rotation effects using only attitude."""

import numpy as np

from .control import STOP
from .model import HALF, LIMIT, Curve, distance, exp, log


def synthesize(curve, target):
    """Restrict the derivative to zero total duration offset. Try longer words on demand."""
    rng = np.random.default_rng(0)
    cap = LIMIT * curve.rate
    for n in (6, 8, 12, 20, 32):

        def error(y):
            turns = curve.B @ exp(y[:, None] * curve.axis)
            prefixes = []
            P = np.eye(3)
            for turn in turns:
                P = P @ turn
                prefixes.append(P @ curve.axis)
            D = np.array(prefixes).T
            return log(target @ P.T), D - D.mean(1, keepdims=True)

        for _ in range(12):
            x = rng.normal(size=n)
            x -= x.mean()
            x *= min(1.4, 0.8 * cap / max(abs(x)))
            err, J = error(x)
            for _ in range(35):
                a = np.linalg.norm(err)
                if a < 1e-8:
                    return (x / curve.rate).tolist()
                dx = J.T @ np.linalg.solve(J @ J.T + 1e-7 * np.eye(3), err)
                for step in (1.0, 0.5, 0.25, 0.125, 0.0625):
                    y = x + step * dx
                    y -= y.mean()
                    if max(abs(y)) > cap:
                        continue
                    e, D = error(y)
                    if np.linalg.norm(e) < a:
                        err, J, x = e, D, y
                        break
                else:
                    break
    return []


def solo(goal, n, execute, max_cycles=1200):
    """execute(port, cycles per burst, list of offsets, tag) returns one attitude."""
    R = np.eye(3)
    info = {"status": "unresolved", "plans": []}
    for j in range(n):
        Q = execute(j, 0, [-HALF], "find")
        moved = distance(R, Q) > 0.05
        R = Q
        if moved:
            break
    else:
        return info
    R = execute(j, 0, [HALF], "balance")
    Q = execute(j, 10, [], "test")
    effect = distance(R, Q)
    k = min(max_cycles, max(1, round(12.0 / max(effect, 0.0001))))
    info.update(port=j, test=effect, cycles=k)
    U = execute(j, k, [-HALF], "read")
    R = execute(j, k, [HALF], "read")
    c = Curve(Q.T @ U, U.T @ R)
    tilt = np.linalg.norm(c.B @ c.axis - c.axis)
    info.update(rate=c.rate, tilt=float(2 * np.arcsin(min(1, tilt / 2))))
    if not c.valid or tilt < 0.01:
        return info
    for _ in range(3):
        word = synthesize(c, R.T @ goal)
        if not word:
            break
        R = execute(j, k, word, "turn")
        gap = distance(R, goal)
        info["plans"].append({"offsets": word, "residual": gap})
        if gap <= STOP:
            info["status"] = "arrived"
            break
    return info
