"""Post hoc evaluation only. Neither sensor policy has access to this experiment."""

import json

import mujoco as mj
import numpy as np

from .calibration import mass
from .rig import machine, metric
from .witness import signal


def fields(r, x):
    """Subtract independent empty and loaded dynamics, in unnormalized units."""
    q = np.zeros(r.n)
    q[r.path] = x
    J = r.map[:, r.path]

    def snapshot(m):
        data = mj.MjData(m)
        data.qpos[:] = r.map @ q
        mj.mj_forward(m, data)
        H = np.empty((m.nv, m.nv))
        mj.mj_fullM(m, data, H)
        return J.T @ H @ J, J.T @ data.qfrc_bias / 9.81

    M, t = snapshot(r.empty)
    N, z = snapshot(r.full)
    return N - M, z - t


def jets(r, step=1e-5):
    g, h = fields(r, np.zeros(6))

    def diff(u):
        p = fields(r, u)
        m = fields(r, -u)
        return [(a - b) / (2 * step) for a, b in zip(p, m, strict=True)]

    d, k = zip(*(diff(u) for u in step * np.eye(6)), strict=True)
    return g, np.stack(d, axis=2), h, np.stack(k, axis=1)


def check(seed):
    r = machine(seed).r
    J, H = metric(r, np.zeros(r.n))
    rank = int(np.linalg.matrix_rank(J, tol=1.0e-10))
    row = {"seed": seed, "rank": rank}
    if rank != 5:
        return row
    g, d, h, k = jets(r)
    np.testing.assert_allclose(g, H, atol=1.0e-12)
    S, _, c, _ = signal(g, d, h, k)
    row.update(projected=float(h @ c), actual=r.mass, signal=float(np.linalg.norm(S)))
    if np.linalg.norm(S) < 1e-9:
        return row
    u = S[0] / np.linalg.norm(S)
    stats = []
    for step in [0.05, 0.01, 0.002, 0.0004]:
        plus, minus = [fields(r, u * x)[0] for x in [step, -step]]
        q = (plus + minus - 2 * g) / step**2
        try:
            inferred = mass(g, d, q, h, k, u)
        except ValueError:
            inferred = None
        stats.append(
            {
                "step": step,
                "estimate": inferred,
                "relative": None if inferred is None else abs(inferred / r.mass - 1.0),
            }
        )
    row["scan"] = stats
    return row


if __name__ == "__main__":
    print(
        json.dumps(
            [check(seed) for seed in range(840200, 840260)], indent=2, allow_nan=False
        )
    )
