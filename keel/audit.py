"""Read stored trials without re-running the policy. Compare to the hidden simulator."""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from tare.blind import HiddenServo
from tare.score import assess, objective


def inertia(s, o, q):
    r = s.r
    m = r.full
    d = mj.MjData(m)
    T = r.map[:, o]
    d.qpos[:] = T @ q
    mj.mj_forward(m, d)
    M = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, M)
    return T.T @ M @ T


def pack(s, states):
    target, U, _ = objective(s)
    p0, _R0 = s.r.pose(s.start)
    frames = np.r_[np.arange(0, len(states) - 1, 15), len(states) - 1]
    pose = [s.r.pose(states[i]) for i in frames]
    pos = np.stack([x[0] for x in pose])
    turns = np.stack([x[1] for x in pose])
    dr = np.rad2deg(Rotation.from_matrix(turns @ U.T).magnitude())
    return np.round(
        np.column_stack(
            (frames, (pos - p0) * 1000, np.linalg.norm(pos - target, axis=1) * 1000, dr)
        ),
        5,
    ).tolist()


def audit(row, folder):
    seed = row["seed"]
    s = HiddenServo(seed, row["axes"], "load")
    with np.load(folder / f"{seed}.npz") as store:
        r = s.r
        assert s.time == row["event"] and row["ports"] == r.n
        assert store["a"].shape[1] == store["b"].shape[1] == 2
        np.testing.assert_array_equal(store["a"][: s.time], store["pull"][: s.time])
        if "outcome" not in row:
            return {"seed": seed}
        s.start = store["start"]
        s.velocity = store["velocity"]
        target, _, _ = objective(s)
        record = {
            "seed": seed,
            "target": ((target - r.pose(s.start)[0]) * 1000).tolist(),
        }
        o = store["order"]
        assert row["support"] == (set(o) == set(r.path))
        assert row["exact_order"] == np.array_equal(o, r.path)
        assert row["exact_tree"] == np.array_equal(store["parent"], r.parent)
        K = store["gain"][o] / s.kp[o]
        tri = np.triu_indices(len(o))

        def check(name, score):
            y = store[name + "_states"]
            assert len(y) == 1500
            result = assess(s, y[-200:])
            np.testing.assert_allclose(
                [score["mm"], score["deg"]],
                [result["mm"], result["deg"]],
                rtol=0,
                atol=1e-8,
            )
            assert result["ok"] == score["ok"]
            return y

        for name in ("initial", "home"):
            record[name] = pack(s, check(name, row[name]))
        choices = store["choices"]
        for pos in [0.0, store["home_q"][o]]:
            lengths = np.linalg.norm(choices - pos, axis=1)
            np.testing.assert_allclose(lengths, lengths[0], atol=1.0e-10, rtol=0)
        assert row["chosen"]["index"] == int(np.argmin(row["risk"]))
        for arm in ("chosen", "fixed"):
            label = "chosen" if row["chosen"]["index"] == 0 else arm
            y = check(label, row[arm]["result"])
            states = store[label + "_waypoint_states"]
            assert len(states) == 720
            q = store[label + "_center"]
            Z = inertia(s, o, q) - inertia(s, o, q * 0)
            truth = (Z * 0.5 * (K[:, None] + K[None, :]))[tri]
            pred = store[label + "_prediction"]
            tangent = store[label + "_tangent"]
            obs = store[label + "_delta"]

            def relative(a, b):
                return float(np.linalg.norm(a - b) / max(np.linalg.norm(b), 1.0e-12))

            np.testing.assert_allclose(
                [relative(pred, obs), relative(tangent, obs)],
                [row[arm]["forecast"], row[arm]["tangent"]],
                atol=1.0e-12,
            )
            record[arm] = {
                "physical": relative(pred, truth),
                "linear": relative(tangent, truth),
                "measurement": relative(obs, truth),
                "trajectory": pack(s, np.vstack([states, y])),
                "truth": truth.tolist(),
                "estimate": pred.tolist(),
                "tangent": tangent.tolist(),
                "measured": obs.tolist(),
            }
        return record


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    args = p.parse_args()
    src = Path(__file__).parent
    rows = json.loads((src / "scores.json").read_text())
    report = [audit(row, args.folder) for row in rows]
    (src / "audit.json").write_text(
        json.dumps(report, separators=(",", ":"), allow_nan=False) + "\n"
    )
    print(len(report), "rows checked")
