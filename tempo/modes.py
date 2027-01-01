"""Replay delivered torque without MuJoCo. Exact linear modes and fourth-order Magnus."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.linalg import eigh
from scipy.spatial.transform import Rotation

from .model import distance, exp

HERE = Path(__file__).parent


def product(R):
    """Chronological tree reduction with a short tail."""
    T = np.eye(3)
    while len(R):
        n = len(R) // 2 * 2
        if n < len(R):
            T = R[-1] @ T
        R = R[:n:2] @ R[1:n:2]
    return T


def segments(moves, live):
    for j, k, xs, *_ in moves:
        scale = 1.8 if j == live else 0.0
        for x in xs or [None]:
            if k:
                for _ in range(k):
                    yield 0.08, scale
                    yield 0.08, -scale
                yield 0.40, 0.0
            if x is not None:
                yield 0.85 + x, scale
                yield 0.85, -scale
                yield 0.40, 0.0


def integrate(D, M, A, live, gain, commands, dt=0.0005):
    r, V = eigh(D, M)
    C = -A @ V
    equilibrium = gain * V[live] / r
    z = np.zeros(len(r))
    theta = np.zeros_like(z)
    Q = np.eye(3)
    durations, controls = np.array(list(commands)).T
    # Integral in modal coordinates and state at each exact switch.
    for start in range(0, len(durations), 256):
        t = durations[start : start + 256]
        ss = controls[start : start + len(t), None] * equilibrium
        decay = np.exp(-t[:, None] * r)
        delta = np.empty_like(ss)
        for i, u in enumerate(ss):
            delta[i] = z - u
            z = u + delta[i] * decay[i]
        theta += (t[:, None] * ss + delta * (1 - decay) / r).sum(0)
        counts = np.ceil(t / dt).astype(int)
        idx = np.repeat(np.arange(len(t)), counts)
        h = (t / counts)[idx, None]
        offset = (np.arange(len(idx)) - (np.cumsum(counts) - counts)[idx])[:, None]

        def angular(node, ss=ss, idx=idx, delta=delta, offset=offset, h=h):
            return (ss[idx] + delta[idx] * np.exp(-(offset + node) * h * r)) @ C.T

        c = np.sqrt(3) / 6
        a, b = angular(0.5 - c), angular(0.5 + c)
        # Qdot = Q [omega]. Earlier increments multiply on the left.
        Q = Q @ product(exp(h * ((a + b) + c * h * np.cross(a, b)) / 2))
    return Q, V @ theta, V @ z


def audit(row, folder):
    j = row["live"]
    with np.load(folder / f"{row['seed']}.npz") as z:
        D = np.diag(z["d"])
        # Reconstruct from inertias instead of reusing the stored reduced matrices.
        WJ = z["W"] * z["j"]
        A = np.linalg.solve(z["lock"], WJ)
        M = np.diag(z["j"]) - WJ.T @ A
        R, q, v = integrate(D, M, A, j, z["gains"][j], segments(row["moves"], j))
        state = z["hold"][-1]
        Q = Rotation.from_quat(state[4:8], scalar_first=True).as_matrix()
        # Nonparallel DC and high-frequency responses suffice for the rank condition.
        a = A[:, j]
        b = A @ np.linalg.inv(M)[:, j]
        return {
            "seed": row["seed"],
            "separation_sine": float(
                np.linalg.norm(np.cross(a, b)) / np.linalg.norm(a) / np.linalg.norm(b)
            ),
            "disagreement_deg": float(np.rad2deg(distance(R, Q))),
            "error_deg": float(np.rad2deg(distance(R, z["goal"]))),
            "angle": float(max(abs(q))),
            "speed": float(max(abs(v))),
        }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    folder = p.parse_args().folder
    rows = json.loads((HERE / "single.json").read_text())
    print(json.dumps([audit(r, folder) for r in rows], indent=2, allow_nan=False))
