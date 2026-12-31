"""Turn endpoint-only impossibility witnesses into actual MuJoCo loads."""

import copy
import json
import sys
from pathlib import Path

import numpy as np

from glide.drive import DT
from nameless.models import SOURCES
from orbit.bench import Scene
from stranger.batch import dump

from .bench import load_mass, score
from .bounds import pack, symmetric
from .report import DATA, recover


def atoms(load):
    """An equal-radius realization of a supported mass distribution, at most 4 atoms."""
    m = load[0]
    c = load[1:4] / m
    J = symmetric(load[4:]) / m
    M = 0.5 * np.trace(J) * np.eye(3) - J
    radius2 = np.trace(M)
    block = np.block([[np.ones((1, 1)), c[None]], [c[:, None], M]])
    ev, V = np.linalg.eigh(block)
    if ev[0] < -1e-9 or radius2 > 0.52**2 + 1e-9:
        raise ValueError("not physical")
    Z = V[:, ev > 1e-12] * np.sqrt(ev[ev > 1e-12])
    H = np.diag([-radius2, 1.0, 1.0, 1.0])
    cols = []
    while Z.shape[1] > 1:
        w, Q = np.linalg.eigh(Z.T @ H @ Z)
        if w[-1] - w[0] > 1.0e-14:
            v = np.sqrt(max(w[-1], 0)) * Q[:, 0] + np.sqrt(max(-w[0], 0)) * Q[:, -1]
            v /= np.linalg.norm(v)
        else:
            v = Q[:, 0]
        cols.append(Z @ v)
        Z = Z @ np.linalg.qr(v[:, None], mode="complete")[0][:, 1:]
    D = np.array(cols + [Z[:, 0]])
    mass = m * D[:, 0] ** 2
    x = D[:, 1:] / D[:, 0, None]
    return mass, x


def mount(b, R, load):
    mass, x = atoms(load)
    m = np.sum(mass)
    c = mass @ x / m
    moment = x.T @ (mass[:, None] * x)
    J = np.trace(moment) * np.eye(3) - moment
    np.testing.assert_allclose(np.r_[m, c * m, pack(J)], load, atol=1e-9)
    inertia = J - m * ((c @ c) * np.eye(3) - np.outer(c, c))
    origin = b.offset[-1, b.target % 6] + R.T @ c
    load_mass(b, m, origin, R.T @ inertia @ R)
    return mass, x


def verify(root, row, bound):
    seed = row["seed"]
    b = Scene(root, list(SOURCES).index(row["name"]), seed, 0.0)
    R = b.d.xmat[b.bodies[-1]].reshape(3, 3).copy()
    with np.load(DATA / "packets" / f"{seed}.npz", allow_pickle=False) as p:
        solver, free = recover(p)
        q = p["dock"]
        b.pose(q, np.eye(3)[2])
        b.goal = p["destination"]
        hold = p["hold"]
        u = p["first"]
        acc = p["acceleration"]
    result = {"seed": seed}
    plans = {k: solver.make(b.goal, free, k) for k in ("endpoint", "project")}
    for sign in ["lower", "upper"]:
        sim = copy.deepcopy(b)
        mass, x = mount(sim, R, np.array(bound[sign]))
        static = (sim.d.qfrc_bias - sim.d.qfrc_passive)[sim.order] * sim.gain
        sim.step(u)
        out = result[sign] = {
            "mass": mass,
            "offset": x,
            "holding_delta": float(np.max(abs(static - hold))),
            "acc_delta": float(np.max(abs(sim.qv()[1] / DT - acc))),
        }
        for k, (path, commands, diag) in plans.items():
            note = out[k] = diag.copy()
            score(sim, path, commands, note)
    return result


if __name__ == "__main__":
    root = Path(sys.argv[1])
    r = json.loads((DATA / "summary.json").read_text())
    selected = r["endpoint"]["denied_necessary"]
    records = (DATA / "results.jsonl").read_text().splitlines()
    bounds = (DATA / "bounds.jsonl").read_text().splitlines()
    with (DATA / "extremes.jsonl").open("w") as f:
        for a, b in zip(records, bounds, strict=True):
            row = json.loads(a)
            if row["seed"] not in selected:
                continue
            out = verify(root, row, json.loads(b)["endpoint"])
            print(dump(out), file=f)
            print(
                row["seed"],
                [
                    (
                        v,
                        out[v]["holding_delta"],
                        out[v]["acc_delta"],
                        out[v]["endpoint"]["maximum"],
                        out[v]["project"]["maximum"],
                    )
                    for v in ("lower", "upper")
                ],
            )
