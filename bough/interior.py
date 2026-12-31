"""Retrospective test without any samples at acceleration switches."""

import numpy as np

from .stroke import close, parent, tree


def observe(data, n):
    # Keep times with a single sample, which excludes both one-sided readings
    # at all switches and the shared stationary boundaries of adjacent strokes.
    t, q, v, a, u = np.split(
        data[:, : 1 + 4 * n], [1, 1 + n, 1 + 2 * n, 1 + 3 * n], axis=1
    )
    _, idx, count = np.unique(
        np.round(t[:, 0], 8), return_index=True, return_counts=True
    )
    ok = idx[count == 1]
    D = np.zeros((n, n), bool)
    S = np.eye(n, dtype=bool)
    score = np.zeros((n, n))
    band = np.linspace(0.75, 1.08, 1321)
    for j in range(n):
        ix = ok[abs(v[ok, j]) > 1.0e-10]
        assert len(ix) >= 14 and np.all(np.count_nonzero(v[ix], axis=1) == 1)
        y = u[ix]
        S[:, j] |= np.ptp(y, axis=0) > 0.0004000001
        x = q[ix, j] - q[ix, j].mean()
        phase = band[:, None] * x
        parts = np.stack(
            np.broadcast_arrays(
                np.ones_like(x), a[ix, j], v[ix, j] ** 2, np.cos(phase), np.sin(phase)
            ),
            axis=2,
        )
        basis, _ = np.linalg.qr(parts, mode="reduced")
        diff = y - basis @ (basis.swapaxes(1, 2) @ y)
        score[:, j] = np.sqrt(np.mean(diff**2, axis=1)).min(axis=0)
        D[:, j] = score[:, j] > 0.0003
    np.fill_diagonal(D, False)
    return D, S | S.T, score


def report(folder, rows):
    from .score import relation

    data = []
    for row in rows:
        with np.load(folder / f"{row['seed']}.npz", allow_pickle=False) as p:
            D, S, score = observe(p["drive"], row["n"])
        T = relation(row["truth"])
        trueS = T | T.T | np.eye(len(T), dtype=bool)
        vis = row["ports"]
        ordered = row["order"]
        off = row["off"]
        depths = np.max(
            np.arange(1, len(vis) + 1)[:, None] * S[np.ix_(ordered, off)], axis=0
        )
        path = [vis.index(i) for i in ordered]
        data.append(
            {
                "seed": row["seed"],
                "false": int((D & ~T).sum()),
                "miss": int((T & ~D).sum()),
                "direct": np.array_equal(parent(close(D)), row["truth"]),
                "tree": np.array_equal(tree(D, S, vis, path), row["truth"]),
                "comparable": np.array_equal(S, trueS),
                "depth": np.array_equal(depths, row["depth"]),
                "lowest_positive": float(score[T].min()),
                "highest_negative": float(
                    score[~T & ~np.eye(len(T), dtype=bool)].max()
                ),
                "directed": D,
                "seen": S,
            }
        )
    return data


if __name__ == "__main__":
    import sys
    from pathlib import Path

    from stranger.batch import dump

    from .score import load

    data = report(Path(sys.argv[1]), load())
    print(dump(data))
