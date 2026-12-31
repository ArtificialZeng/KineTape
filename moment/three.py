"""Three static observations of an upright mechanism and an unseen goal pose."""

import sys
from pathlib import Path

import numpy as np

from stranger.batch import SHAPES, dump
from stranger.sense import Frame, Limits, detect

from .arena import Arena, worst_direction
from .compact import chart, fit
from .law import UP


def measure(b, q):
    p, u = b.exact(q)
    r = np.concatenate([np.eye(3)[None], b.audit.site_xmat[b.s].reshape(-1, 3, 3)])
    return Frame(q, r, p, u)


def test(seed, n, shape):
    b = Arena(seed, n, shape)
    rng = np.random.default_rng(2217 * seed)
    start = measure(b, np.zeros(n))
    samples = [measure(b, rng.uniform(-0.63, 0.63, n)) for _ in range(3)]
    body, _ = detect(start, samples, Limits(rho=0, alpha=0), min_travel=1e-10)
    out = {"seed": seed, "n": n, "shape": shape, "graph": False}
    if body is None:
        return out
    out["graph"] = set(body.labels) == set(b.truth["edges"])
    try:
        theta, smallest = fit(body, [(s.q, UP, s.u) for s in samples])
        q = rng.uniform(-0.59, 0.59, n)
        matrix = chart(body, q, theta)
        exact = b.truth_table(q)
        _, error = worst_direction(matrix - exact)
        out.update(
            terms=len(theta),
            min_sv=smallest,
            worst=float(error.max()),
            query=q,
            estimate=matrix,
            truth=exact,
        )
    except ValueError:
        out["rank_failure"] = True
    return out


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(parents=True, exist_ok=True)
    rows = [
        test(88000 + i * 6 + j, n, shape)
        for i, shape in enumerate(SHAPES)
        for j, n in enumerate([4, 6, 8, 12, 16, 24])
    ]
    (dest / "three.json").write_text(dump(rows) + "\n")
    values = [r["worst"] for r in rows if "worst" in r]
    print(len(values), sum(r["graph"] for r in rows), np.median(values), max(values))
