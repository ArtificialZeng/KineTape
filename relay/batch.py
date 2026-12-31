"""One forward batch on held-out structures. No search or parameter fitting."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .experiment import AMP, HEIGHT, NOISE, build, play, sense
from .model import H4, decode, grid, handoff
from .parts.three import recover


def compare(seed):
    L = 8 if seed < 31032 else 12
    empty, loaded, true, forces, meta = build(seed, L)
    n = L * L
    colors, edges = grid(L)
    noise = np.random.default_rng(seed + 1500).uniform(
        -NOISE / AMP, NOISE / AMP, (n, 5)
    )
    # Designs use the same peak command and all ports in every column.
    Y = sense(empty, H4[colors]) + noise[:, :4]
    four = decode(Y)
    i, j = np.indices((L, L))
    D3 = np.ones((3, 3)) - 2 * np.eye(3)
    y3 = (sense(empty, D3[((j + 2 * i) % 3).ravel()]) + noise[:, :3]) @ np.linalg.inv(
        D3
    )
    a, b, c = recover(y3.reshape(L, L, 3))
    three = np.diag(a.ravel())
    for (u, v), w in zip(edges, np.r_[b.ravel(), c.T.ravel()]):
        three[u, v] = three[v, u] = -w
    D5 = np.ones((5, 5)) - 2 * np.eye(5)
    c5 = ((j + 2 * i) % 5).ravel()
    y5 = (sense(empty, D5[c5]) + noise) @ np.linalg.inv(D5)
    five = np.diag(y5[np.arange(n), c5])
    nominal = np.eye(n) * 200.0
    for u, v in edges:
        five[u, v] = five[v, u] = (y5[u, c5[v]] + y5[v, c5[u]]) / 2
        w = 152.5 * 0.87
        nominal[u, v] = nominal[v, u] = -w
        nominal[u, u] += w
        nominal[v, v] += w

    def physical(K):
        est = K.copy()
        est[~np.eye(n, dtype=bool) & (est > 0)] = 0
        if min(est.sum(1)) <= 0:
            raise ValueError("lost diagonal dominance")
        return est

    models = {
        "three": physical(three),
        "four": physical(four),
        "five": physical(five),
        "nominal": nominal,
        "oracle": true,
    }
    out = {}
    for name in [
        "four",
        "three",
        "five",
        "nominal",
        "oracle",
        "blend",
        "staged",
        "drift",
    ]:
        A = models.get(name, models["four"])
        frames = handoff(A, forces, HEIGHT)
        if name == "drift":
            # A fresh mechanical mismatch AFTER calibration.
            loaded.jnt_stiffness[:n] *= 1.10
        record = seed == 31000 and name in ("four", "blend")
        res, t, pose = play(
            loaded, frames if name in ("blend", "staged") else (frames, A), name, record
        )
        res["peak_entry_error_N_m"] = float(abs(A - true).max())
        out[name] = res
        if record:
            meta[name + "_series"] = np.c_[t[4::5], pose].round(8).tolist()
    meta["outcomes"] = out
    return meta


def collect(dest):
    dest = Path(dest)
    dest.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(compare, range(31000, 31048)))
    sample = rows[0]
    np.savez_compressed(
        dest / "replay.npz",
        **{k: np.array(sample.pop(k + "_series")) for k in ["blend", "four"]},
    )
    (dest / "runs.json").write_text(json.dumps(rows, separators=(",", ":")) + "\n")
    for name in sample["outcomes"]:
        batch = [x["outcomes"][name] for x in rows]
        print(
            name,
            "matched",
            sum(all(r["keyframes"]) for r in batch),
            "all quality",
            sum(
                all(r["keyframes"])
                and r["peak_height_error_mm"] <= 0.1
                and r["peak_tilt_deg"] <= 0.1
                for r in batch
            ),
        )
        for k in [
            "peak_height_error_mm",
            "peak_tilt_deg",
            "peak_command_N",
            "peak_entry_error_N_m",
        ]:
            print(k, np.round(np.percentile([r[k] for r in batch], [50, 100]), 6))


if __name__ == "__main__":
    collect(sys.argv[1])
