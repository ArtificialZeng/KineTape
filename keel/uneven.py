"""Separate nonuniform speed evaluation, same one-port task under inverse dynamics."""

import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from plumb.rig import Machine

from .rate import select
from .turn import TOL, stroke


def evaluate(seed):
    r = Machine(seed, 6 + seed % 5)
    rng = np.random.default_rng(seed + 100015)
    goal = float(np.deg2rad(rng.uniform(70.0, 115.0)))
    base = rng.uniform(-0.22, 0.22, r.n)
    scale = rng.uniform(0.6, 1.4, r.n)
    bias = rng.uniform(-0.9, 0.9, r.n)
    phases = rng.uniform(-np.pi, np.pi, 2)
    eps = 1.0e-5
    noise = rng.uniform(-eps, eps, (34, r.n))

    def current(m, q, v, a):
        d = mj.MjData(m)
        d.qpos[:] = r.map @ q
        d.qvel[:] = r.map @ v
        d.qacc[:] = r.map @ a
        mj.mj_inverse(m, d)
        return bias + scale * (
            r.map.T @ d.qfrc_inverse + r.viscous * v + r.armature * a
        )

    zero = np.zeros(r.n)
    pre = current(r.empty, base, zero, zero) + noise[0]
    post = current(r.full, base, zero, zero) + noise[1]

    def instrument():
        count = 2

        def read(k, q):
            nonlocal count
            axis = np.eye(r.n)[k]
            p, t = 17 * q + phases[0], 9 * q + phases[1]
            v = 1.0 + 0.2 * np.sin(p) + 0.09 * np.cos(t)
            a = v * (3.4 * np.cos(p) - 0.81 * np.sin(t))
            y = (
                current(r.full, base + q * axis, v * axis, a * axis)[k]
                + noise[count, k]
            )
            count += 1
            return [float(y), float(v), float(a)]

        return read

    out = select(pre, post, goal, eps, instrument())
    # Misspecified four-sample comparator keeps its own grid and stopping rule.
    echo = instrument()
    other = stroke(pre, post, goal, eps, lambda k, q: echo(k, q)[0])
    data = {
        "seed": seed,
        "goal": goal,
        "eps": eps,
        "before": pre.tolist(),
        "after": post.tolist(),
        "adjusted": out,
        "constant": other,
    }
    k = out["port"]
    if k is None:
        return data
    true = float(np.linalg.norm(r.W[k]))
    data.update(rate=true, kind=int(r.kind[k]), carrier=k in r.path.tolist())
    for x in (out, other):
        assert x["port"] == k
        angle = Rotation.from_matrix(
            r.pose(base + x["end"] * np.eye(r.n)[k])[1] @ r.pose(base)[1].T
        ).magnitude()
        x["error"] = float(abs(goal - angle))
        x["success"] = bool(x["reason"] == "commit" and x["error"] <= TOL)
    return data


if __name__ == "__main__":
    rows = [evaluate(i) for i in range(405000, 405040)]
    Path(__file__).with_name("uneven.json").write_text(
        json.dumps(rows, separators=(",", ":"), allow_nan=False) + "\n"
    )
