"""Predeclared simulation and endpoint evaluation. Run once per fresh directory."""

import json
import sys
from pathlib import Path

import numpy as np

from .policy import LIMIT, perform
from .rig import Machine
from .signal import COUNT


def cases():
    for i in range(256):
        yield 1941300 + i, ("random", "grid")[i % 2], 0.0001
    for i in range(64):
        yield 1942300 + i, ("random", "grid")[i % 2], 0.004
    for i in range(32):
        for family in ["fork", "chain"]:
            yield 1943300 + i, family, 0.0001


def ident(m):
    return f"{m.seed}-{m.family}"


def pair(x):
    return [x.real, x.imag]


def record(m):
    history = perform(m.n, m.goal, m.sigma, m.sense)
    assert m.tick == 2 * (COUNT + 1)
    cmd, y = [np.concatenate(x) for x in zip(*m.record, strict=True)]
    actual = cmd[-1, 0, 1:]
    eligible = history[-1][1] == "go"
    assert np.allclose(actual, history[-1][3] if eligible else 0, rtol=0, atol=1e-13)
    row = {
        "seed": m.seed,
        "family": m.family,
        "sigma": m.sigma,
        "n": m.n,
        "goal": pair(m.goal),
        "parent": m.parent.tolist(),
        "tip": m.tip,
        "radius": abs(m.p),
        "mass": (m.mass / m.load).tolist(),
        "axes": list(map(pair, m.v / m.p)),
        "peak": float(abs(cmd[:, 0, 1:]).max()),
        "level": float(y.std()),
        "action": actual.tolist(),
        "looks": [],
    }
    for count, state, body, q, bound in history:
        look = {"count": count, "state": state}
        if body is not None:
            err = m.errors(q, m.goal).max()
            accurate = bool(np.array_equal(m.parent, body.parent) and body.tip == m.tip)
            look.update(
                bound=bound, peak=float(abs(q).max()), error=err, structure=accurate
            )
        row["looks"].append(look)
    if eligible:
        body = history[-1][2]
        row.update(
            estimated_parent=body.parent.tolist(),
            estimated_tip=body.tip,
            estimated_mass=body.mass.tolist(),
            estimated_axes=list(map(pair, body.axes)),
            errors=m.errors(actual, m.goal).tolist(),
        )
    return row, y


def main(path):
    path.mkdir(parents=True, exist_ok=False)
    rows = []
    for seed, family, sigma in cases():
        m = Machine(seed, family, sigma)
        row, y = record(m)
        np.save(path / (ident(m) + ".npy"), y)
        if family == "fork":
            first = m
        if family == "chain":
            for a, b, machine in [(rows[-1], row, first), (row, rows[-1], m)]:
                if "errors" in b:
                    a["exchanged"] = float(
                        machine.errors(b["action"], machine.goal).max()
                    )
                a["shared_floor"] = abs(m.goal.real) / 3
        rows.append(row)
    (path / "scores.json").write_text(
        json.dumps(rows, allow_nan=False, separators=(",", ":")) + "\n"
    )
    print("decisions", len(rows), "tolerance", LIMIT)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
