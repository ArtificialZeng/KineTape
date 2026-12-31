"""Leaf-first interpolation from exactly ten simultaneous inverse dynamics rows."""

import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from nameless.models import SOURCES
from stranger.batch import dump
from stranger.sim import mount

from .arena import Running
from .drive import sense
from .dynamics import regressor


def leaf_fit(body, X, y):
    residual = y.copy()
    n = body.n
    theta = np.zeros(13 * n)
    ranks = []
    last = []
    for _, j, m, *_ in reversed(body.edges):
        idx = np.r_[10 * (j - 1) : 10 * j, 10 * n + m, 11 * n + m, 12 * n + m]
        Z = X[:, :, idx]
        x, _, r, s = np.linalg.lstsq(Z[:, m], residual[:, m], rcond=1.0e-10)
        theta[idx] = x
        residual -= Z @ x
        ranks.append(int(r))
        last.append(float(s[r - 1]))
    return theta, ranks, min(last)


def ten(m, order, gain, home, cloud, hidden, seed):
    n = m.nv
    rng = np.random.default_rng(17 * seed)
    d = mj.MjData(m)

    def sample(q, v, a):
        d.qpos[:] = home
        d.qpos[order] += gain * q
        d.qvel[order] = gain * v
        d.qacc[order] = gain * a
        mj.mj_inverse(m, d)
        if d.nefc:
            raise ValueError("constraint")
        return d.qfrc_inverse[order] * gain

    # Home is only a point cloud. The first two of the ten measurement
    # states double as the second and third visual observations.
    q = rng.uniform(-0.61, 0.61, (30, n))
    v = rng.uniform(-2.5, 2.5, (30, n))
    a = rng.uniform(-12.0, 12.0, (30, n))
    frames = []
    for mask, x in enumerate([np.zeros(n), q[0], q[1]]):
        keep = rng.permutation(np.flatnonzero(hidden.ravel() != mask))
        sample(x, np.zeros(n), np.zeros(n))
        frames.append((x, cloud(d)[keep]))
    body, _, _, _ = sense(frames, 0, 0.0)
    y = np.stack([sample(*row) for row in zip(q, v, a, strict=True)])
    X = regressor(body, q, v, a)
    theta, ranks, sv = leaf_fit(body, X[:10], y[:10])
    error = np.abs(X[10:] @ theta - y[10:])
    return {
        "seed": seed,
        "n": n,
        "local_ranks": ranks,
        "min_sv": sv,
        "max_error": float(error.max()),
        "max_force": float(np.max(abs(y[10:]))),
        "fit": float(np.max(abs(X[:10] @ theta - y[:10]))),
    }


def external(path, idx):
    seed = 93000 + idx
    b = Running(path, list(SOURCES)[idx], seed, 0.0)

    def cloud(d):
        r = d.xmat[b.bodies].reshape(-1, 3, 3)
        return (d.xpos[b.bodies, None] + b.offset @ r.transpose(0, 2, 1)).reshape(-1, 3)

    return {
        "tree": list(SOURCES)[idx],
        **ten(b.m, b.order, b.gain, b.home, cloud, b.hidden, seed),
    }


def generated(seed, n, shape):
    m, order, gain, sites, *_ = mount(seed, n, shape)
    bodies = m.site_bodyid[sites]
    rng = np.random.default_rng(seed + 2)
    offset = rng.uniform(-0.065, 0.065, (n, 6, 3))
    hidden = np.array([rng.permutation(6) // 2 for _ in range(n)])

    def cloud(d):
        r = d.xmat[bodies].reshape(-1, 3, 3)
        return (d.xpos[bodies, None] + offset @ r.transpose(0, 2, 1)).reshape(-1, 3)

    return {"tree": shape, **ten(m, order, gain, m.qpos0, cloud, hidden, seed)}


if __name__ == "__main__":
    root = Path(sys.argv[1])
    out = Path(sys.argv[2])
    out.mkdir(exist_ok=True, parents=True)
    with (out / "ten.jsonl").open("w") as f:
        for i in range(20):
            if i < 8:
                row = external(root, i)
            else:
                row = generated(
                    93000 + i,
                    [8, 16, 24][(i - 8) // 4],
                    ["chain", "fork", "forest", "slides"][i % 4],
                )
            print(dump(row), file=f, flush=True)
            print(row["seed"], row["n"], row["tree"], row["max_error"], flush=True)
