"""Separate prescribed-velocity experiment. The current channel has fixed unknown scale."""

import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from plumb.rig import Machine

from .turn import TOL, stroke


def simulate(seed, axes):
    r = Machine(seed, axes)
    rng = np.random.default_rng(seed + 17031)
    goal = np.deg2rad(rng.uniform(70.0, 115.0))
    scale = rng.uniform(0.6, 1.4, r.n)
    offset = rng.uniform(-0.9, 0.9, r.n)
    perturb = rng.uniform(-1.0, 1.0, (27, r.n))
    q0 = rng.uniform(-0.22, 0.22, r.n)
    original = r.pose(q0)[1]

    def current(model, q, v):
        data = mj.MjData(model)
        data.qpos[:] = r.map @ q
        data.qvel[:] = r.map @ v
        # Inverse dynamics at zero acceleration during prescribed tracking.
        mj.mj_forward(model, data)
        return offset + scale * (r.map.T @ data.qfrc_bias + r.viscous * v)

    pre = current(r.empty, q0, np.zeros(r.n))
    post = current(r.full, q0, np.zeros(r.n))
    row = {
        "seed": seed,
        "axes": axes,
        "goal_deg": float(np.rad2deg(goal)),
        "path": r.path.tolist(),
        "cases": [],
    }
    for eps in (1.0e-5, 1.0e-4, 1.0e-3):
        before = pre + eps * perturb[0]
        after = post + eps * perturb[1]
        count = 2

        def read(k, q, eps=eps):
            nonlocal count
            velocity = np.eye(r.n)[k]
            cur = current(r.full, q0 + q * velocity, velocity)
            value = cur[k] + eps * perturb[count, k]
            count += 1
            return value

        out = stroke(before, after, goal, eps, read)
        out.update(eps=eps, before=before.tolist(), after=after.tolist())
        k = out["port"]
        out["success"] = False
        if k is not None:
            gain = float(np.linalg.norm(r.W[k]))

            def angle(q, k=k):
                R = r.pose(q0 + q * np.eye(r.n)[k])[1]
                return float(Rotation.from_matrix(R @ original.T).magnitude())

            moved = angle(out["end"])
            residual = abs(moved - goal)
            out.update(
                kind=int(r.kind[k]),
                rate=gain,
                support=k in r.path.tolist(),
                angle_deg=float(np.rad2deg(moved)),
                error_deg=float(np.rad2deg(residual)),
                nominal_deg=float(np.rad2deg(abs(angle(goal / 0.94) - goal))),
                contains=all(
                    t[2] is not None and t[2] - 1.0e-10 <= gain <= t[3] + 1.0e-10
                    for t in out["track"]
                ),
                success=bool(out["reason"] == "commit" and residual <= TOL),
            )
        row["cases"].append(out)
    return row


if __name__ == "__main__":
    path = Path(__file__).with_name("strokes.json")
    rows = [simulate(391800 + i, 6 + i % 5) for i in range(100)]
    path.write_text(json.dumps(rows, allow_nan=False, separators=(",", ":")) + "\n")
