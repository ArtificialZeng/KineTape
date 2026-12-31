"""Two-transition identifiability experiment. No reaching or holding in this test."""

import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .batch import SHAPES, dump
from .inflight import Moving, dynamic
from .sense import Frame, Limits, detect
from .sim import Bench, unit


def decode(f0, f1, f2, lim):
    """Two transitions from rest. Ideal point estimates, no post-hoc clipping."""
    model, stats = detect(f0, [f1, f2], lim, min_travel=1e-10)
    if model is None:
        return None, stats
    A, _, a = dynamic(model, f0)
    B, _, b = dynamic(model, f1)
    n = model.n
    mass = np.linalg.solve(A[:, :n], a)
    spring = (b - B[:, :n] @ mass) / f1.q
    return (model, mass, spring), stats


def corrupt(f, lim, rng):
    n = len(f.q)
    p = f.p.copy()
    R = f.R.copy()
    p[1:] += unit(rng, n) * rng.uniform(0, lim.rho, (n, 1))
    R[1:] = (
        Rotation.from_rotvec(
            unit(rng, n) * rng.uniform(0, lim.alpha, (n, 1))
        ).as_matrix()
        @ R[1:]
    )
    if f.u is not None:
        return Moving(
            f.q,
            R,
            p,
            f.u + rng.uniform(-lim.meter, lim.meter, n),
            f.velocity,
            f.next_velocity,
        )
    return Frame(f.q, R, p, None)


def test(seed, n, shape):
    ideal = Limits(rho=0, alpha=0, meter=0)
    b = Bench(seed, n, shape, ideal)
    rng = np.random.default_rng(13 * seed)
    frames = []
    for _ in range(2):
        f = b.sample()
        v = b.d.qvel[b.i] / b.g
        u = rng.uniform(-45.0, 45.0, n)
        b.d.ctrl[:] = u
        mj.mj_step(b.m, b.d)
        mj.mj_forward(b.m, b.d)
        frames.append(Moving(f.q, f.R, f.p, u, v, b.d.qvel[b.i] / b.g))
    frames.append(b.sample())
    row = {
        "n": n,
        "shape": shape,
        "seed": seed,
        "min_first_q": min(abs(frames[1].q)),
        "max_first_q": max(abs(frames[1].q)),
    }
    limits = Limits()
    for key, obs, spec in [
        ("exact", frames, ideal),
        ("noisy", [corrupt(f, limits, rng) for f in frames], limits),
    ]:
        result, stats = decode(*obs, spec)
        item = {"candidates": stats.get("hypotheses"), "unique": result is not None}
        if result is not None:
            body, m, k = result
            item.update(
                graph=set(body.labels) == set(b.truth["edges"]),
                gain=max(abs(body.gains - b.g)),
                mass=max(abs(m - b.truth["mass"])),
                spring=max(abs(k - b.truth["stiff"])),
            )
        row[key] = item
    return row


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(parents=True, exist_ok=True)
    rows = [
        test(86000 + i * 6 + j, n, shape)
        for i, shape in enumerate(SHAPES)
        for j, n in enumerate([4, 6, 8, 12, 16, 24])
    ]
    (dest / "ticks.json").write_text(dump(rows) + "\n")
    for key in ("exact", "noisy"):
        data = [r[key] for r in rows if r[key]["unique"]]
        print(
            key,
            len(data),
            sum(d["graph"] for d in data),
            [
                max((d[k] for d in data), default=None)
                for k in ("gain", "mass", "spring")
            ],
        )
