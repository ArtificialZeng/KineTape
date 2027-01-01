"""Post hoc. Extract the chosen model from saved sensors and test new motor configurations."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from plumb.algebra import moving
from tare.blind import HiddenServo

from .agent import prepare
from .report import read
from .rig import machine
from .soft import adjust
from .task import frame


def chart(pose, approach, up):
    points = [pose(q) for q in approach]
    E = frame(up, [v[0] for v in points])
    origin, initial = points[0]

    def coordinates(q):
        p, R = pose(q)
        return 1000 * (E.T @ (p - origin)), E.T @ R @ initial.T @ E

    return coordinates


def inspect(job):
    row, folder = job
    seed = row["seed"]
    action = row["active"]
    with np.load(folder / f"{seed}.npz", allow_pickle=False) as z:
        case = prepare(z["a"], z["u"], row["estimated"], z["b"], z["v"])
        h, reduced = case.fit(legacy=action["key"] == "six")
        if action["key"] == "signed":
            assert reduced
            h = adjust(case, h)
        if row["stop"] == "visit":
            h, _ = case.update(h, z["visit_ref"], z["visit_obs"])
        f = h.f
        assert f.order.tolist() == row["order"]
        keys = action.get("source", "active")
        states = z[keys + "_states"]
        if row["stop"] == "visit":
            states = np.vstack((z["visit_obs"][:, 0], states))
        command = z[keys + "_q"]
        approach = z["approach"]
        goal = z["delta"] * 1000
        target = z["turn"]

    # Scoring starts here. No truth alignment is used in the pose test.
    s = machine(seed) if seed % 2 == 0 else HiddenServo(seed, 6, "load")
    r = s.r
    actual = chart(r.pose, approach, np.array([0.0, 0.0, 1.0]))
    predict = chart(lambda q: moving(f, q[f.order]), case.approach, f.up)
    anchor = int(np.min(r.path))
    ratio = case.gain[anchor] / s.kp[anchor]
    gain = case.gain[r.path] / (s.kp[r.path] * ratio)
    I = np.sort(r.full.body_inertia[r.cargo])
    moments = np.linalg.eigvalsh(f.I) / ratio
    w = np.linalg.norm(f.W, axis=1)
    pitch = np.sum(f.W * f.P, axis=1) / np.maximum(w**2, 1.0e-12)
    kind = np.where(w < 0.25, 1, np.where(abs(pitch) < 0.02, 2, 3))

    def distance(a, b):
        p, Q = a
        y, R = b
        return [
            float(np.linalg.norm(p - y)),
            float(np.rad2deg(Rotation.from_matrix(Q @ R.T).magnitude())),
        ]

    qs = np.random.default_rng(seed + 94000).uniform(-0.18, 0.18, (12, r.n))
    samples = np.array([distance(actual(q), predict(q)) for q in qs])
    times = np.r_[np.arange(0, len(states) - 1, 20), len(states) - 1]
    track = np.array([actual(states[j])[0] for j in times])
    return {
        "seed": seed,
        "frames": len(states),
        "track_mm": track.round(4).tolist(),
        "goal_mm": goal.tolist(),
        "angle_deg": float(np.rad2deg(Rotation.from_matrix(target).magnitude())),
        "model_endpoint": distance(predict(command), (goal, target)),
        "mass_ratio": float(f.mass / case.gain[anchor]),
        "true_ratio": float(r.mass / s.kp[anchor]),
        "mass_pct": float(100 * abs(f.mass / (r.mass * ratio) - 1)),
        "gain_pct": float(100 * max(abs(gain - 1))),
        "moments_pct": float(100 * np.linalg.norm(moments - I) / np.linalg.norm(I)),
        "kinds": kind.tolist(),
        "actual": r.kind[f.order].tolist(),
        "queries": samples.tolist(),
        "passes": int(np.sum((samples[:, 0] <= 1) & (samples[:, 1] <= 0.5))),
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--jobs", type=int, default=3)
    args = ap.parse_args()
    with ProcessPoolExecutor(args.jobs) as pool:
        data = list(pool.map(inspect, [(r, args.folder) for r in read("duel")]))
    print(json.dumps(data, allow_nan=False))
