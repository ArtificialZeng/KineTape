"""Find a short linear witness against any fixed load within the declared box."""

import json
from pathlib import Path

import numpy as np
from scipy.optimize import linprog

from glide.drive import DT

from .moving import LIMITS, observations
from .policy import discover_arm, locate
from .watch import CLOCK, THRESHOLD, WINDOW

ROOT = Path(__file__).with_name("watch_data")


def support(v):
    # Max v·[m,m*c,m*j] over a positive mass interval and independent
    # normalized coefficient intervals. This also covers nonphysical inertias.
    unit = v[0] + sum(
        max(x * lo, x * hi) for x, (lo, hi) in zip(v[1:], LIMITS[1:], strict=True)
    )
    return max(unit / LIMITS[0][0], unit / LIMITS[0][1])


def witness(Z, y):
    # Minimize absolute peak error in *unscaled* motor coordinates.
    n = len(y)
    A = np.column_stack([np.vstack([Z, -Z]), -np.ones(2 * n)])
    b = np.r_[y, -y]
    H = []
    for j, (lo, hi) in enumerate(LIMITS[1:], start=1):
        e = np.zeros(11)
        e[j] = 1.0
        e[0] = -hi
        H.append(e.copy())
        e[0] = -lo
        H.append(-e)
    lo, hi = LIMITS[0]
    lp = linprog(
        np.eye(11)[-1],
        A_ub=np.vstack([A, H]),
        b_ub=np.r_[b, np.zeros(len(H))],
        bounds=[(1 / hi, 1 / lo)] + [(None, None)] * 9 + [(0, None)],
        options={
            "dual_feasibility_tolerance": 1e-9,
            "primal_feasibility_tolerance": 1e-9,
        },
    )
    if not lp.success:
        raise ValueError(lp.message)
    v = lp.ineqlin.marginals
    a = v[:n] - v[n : 2 * n]
    a /= max(1.0, np.linalg.norm(a, ord=1))
    dual = float(a @ y - support(Z.T @ a))
    assert abs(dual - lp.fun) < 1e-7
    return {
        "minimum": lp.fun,
        "lower": dual,
        "load": lp.x[:-1].tolist(),
        "weights": [[int(k), float(a[k])] for k in np.flatnonzero(a)],
        "Z": Z.tolist(),
        "y": y.tolist(),
    }


def audit(seed, case):
    with np.load(ROOT / f"packets/{seed}.npz", allow_pickle=False) as p:
        body, _, tip, theta, _ = discover_arm(p)
        first = locate(body, tip, theta, p["first_q"], p["first_u"])
        Q, U = p[case + "_q"], p[case + "_u"]
    rows = []
    for clock in CLOCK:
        end = round(clock * 0.001 / DT)
        Z, y = observations(
            body, tip, theta, Q[end - WINDOW : end + 1], U[end - WINDOW : end]
        )
        row = witness(Z, y)
        row["clock"] = clock
        rows.append(row)
    return {
        "seed": seed,
        "case": case,
        "original": first.local.tolist(),
        "threshold": THRESHOLD,
        "limits": LIMITS,
        "windows": rows,
    }


if __name__ == "__main__":
    study = audit(109000, "late")
    for r in study["windows"]:
        print(r["clock"], round(r["lower"], 7), len(r["weights"]))
    (ROOT / "witness.json").write_text(json.dumps(study, separators=(",", ":")) + "\n")
