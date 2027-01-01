"""A second prospective cohort for the point estimator, plus a separate retrospective."""

import json
import sys
from pathlib import Path

import numpy as np

from .policy import LIMIT, LOOKS, Wait, fit, infer
from .refit import perform_refit, plan
from .rig import Machine
from .signal import COUNT
from .study import ident, pair


def decision(m, y, result):
    state, body, options = result
    n = m.n
    row = {
        "seed": m.seed,
        "family": m.family,
        "sigma": m.sigma,
        "n": n,
        "state": state,
        "goal": pair(m.goal),
        "parent": m.parent.tolist(),
        "tip": m.tip,
        "radius": abs(m.p),
        "level": float(y.std()),
        "mass": (m.mass / m.load).tolist(),
        "axes": list(map(pair, m.v / m.p)),
    }
    if body is not None:
        row.update(
            estimated_parent=body.parent.tolist(),
            estimated_tip=body.tip,
            estimated_mass=body.mass.tolist(),
            estimated_axes=list(map(pair, body.axes)),
            structure=bool(np.array_equal(body.parent, m.parent) and body.tip == m.tip),
        )
    for name, (q, width) in options.items():
        row[name] = {
            "risk": width,
            "error": float(max(m.errors(q, m.goal))),
            "action": q.tolist(),
        }
    if state in options:
        row["error"] = row[state]["error"]
    # Same prefix, conservative rule evaluated at the same fixed horizon.
    try:
        baseline = infer(
            fit(y[: COUNT + 1], n, m.sigma, False),
            fit(y[COUNT + 1 :], n, m.sigma, True),
        )
        q, b = baseline.plan(m.goal)
        row["original"] = bool(b <= LIMIT and max(abs(q)) <= 1)
    except Wait:
        row["original"] = False
    return row


def run(path, old):
    path.mkdir(parents=True, exist_ok=False)
    rows = []
    for start, size, sigma in [
        (1942300, 64, 0.004),
        (1951300, 128, 0.004),
        (1952300, 64, 0.012),
    ]:
        for i in range(size):
            m = Machine(start + i, ("random", "grid")[i % 2], sigma)
            name = ident(m) + ".npy"
            cutoff = COUNT + 1 + LOOKS[-1]
            if start == 1942300:
                y = np.load(old / name)[:cutoff]
                row = decision(m, y, plan(m.n, y, sigma, m.goal))
                row["retrospective"] = True
            else:
                result = perform_refit(m.n, m.goal, m.sigma, m.sense)
                cmd, y = [np.concatenate(x) for x in zip(*m.record, strict=True)]
                row = decision(m, y[:cutoff], result)
                row["retrospective"] = False
                row["peak"] = float(abs(cmd[:, 0, 1:]).max())
                expected = row[row["state"]]["action"] if "error" in row else 0
                assert np.allclose(cmd[-1, 0, 1:], expected, rtol=0, atol=1e-12)
                np.save(path / name, y)
            rows.append(row)
    (path / "refit.json").write_text(
        json.dumps(rows, separators=(",", ":"), allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    run(Path(sys.argv[1]), Path(sys.argv[2]))
