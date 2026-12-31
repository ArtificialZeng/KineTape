"""Propagate a low-rank dynamics perturbation to a task point along a launch."""

import numpy as np

from glide.drive import DT, DURATION
from glide.dynamics import regressor


def linearize(model, path, grid):
    """Differentiate learned inverse dynamics. The simulator is unavailable."""
    q, v, a = (x[grid] for x in path)
    n = model.body.n
    Y = regressor(model.body, q, v, a)
    u = Y @ model.theta
    change = []
    for j in range(3):
        h = 1.0 if j == 2 else 1e-6
        base = [np.repeat(x, n, axis=0) for x in (q, v, a)]
        base[j] += h * np.tile(np.eye(n), (len(grid), 1))
        values = regressor(model.body, *base) @ model.theta
        change.append(
            ((values.reshape(len(grid), n, n) - u[:, None]) / h).transpose(0, 2, 1)
        )
    K, D, M = change
    if np.min(np.linalg.eigvalsh(M)) <= 0.01:
        raise ValueError("indefinite mass along path")
    return K, D, M, Y


def risk(model, tip, path, noise, stride=40):
    n = model.body.n
    arrival = round(DURATION / DT)
    steps = len(path[0])
    grid = np.unique(
        np.r_[np.arange(0, steps, stride), arrival - 1, arrival, arrival + 1, steps - 1]
    )
    K, D, M, Y = linearize(model, path, grid)
    # Perturb the recorded responses along retained SVD directions.
    W = (Y @ model.v.T) / model.s
    B = -np.linalg.solve(M, np.concatenate([K, D, W], axis=-1))
    J = model.body.jacobian(model.body.forward(path[0][-1]))[0][tip]
    Q = np.pad(np.eye(n), ((0, 0), (0, n + model.rank)))
    V = np.pad(np.eye(n), ((0, 0), (n, model.rank)))
    scale = max(model.rms, 1e-5)
    scales = np.r_[
        np.repeat(noise / np.sqrt(3), n),
        np.repeat(noise / (np.sqrt(3) * 0.014), n),
        np.repeat(scale, model.rank),
    ]
    peak = state = param = 0.0
    for g, (start, end) in enumerate(zip(grid, np.r_[grid[1:], steps], strict=True)):
        A = B[g].copy()
        delta = (B[g + 1] - A) / (end - start) if g + 1 < len(grid) else 0.0
        for t in range(start, end):
            acc = A[:, :n] @ Q + A[:, n : 2 * n] @ V
            acc[:, 2 * n :] += A[:, 2 * n :]
            V += DT * acc
            Q += DT * V
            A += delta
            if t + 1 >= arrival:
                impact = (J @ Q) * scales
                peak = max(peak, float(np.linalg.norm(impact)))
                state = max(state, float(np.linalg.norm(impact[:, : 2 * n])))
                param = max(param, float(np.linalg.norm(impact[:, 2 * n :])))
    return {"score": peak, "launch_component": state, "model_component": param}


def screen(model, tip, path, noise):
    try:
        data = risk(model, tip, path, noise)
    except (ValueError, np.linalg.LinAlgError):
        return {"allow": False, "reason": "local dynamics"}
    return {
        **data,
        "allow": bool(np.isfinite(data["score"]) and data["score"] <= 0.00060),
    }
