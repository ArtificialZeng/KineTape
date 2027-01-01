"""Export the missing high-rate signals and independently score stored hold states."""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from plumb.rig import Machine

from .encoder import inspect as event_data
from .world import force


def static(r, q):
    def at(m):
        d = mj.MjData(m)
        d.qpos[:] = r.map @ q
        mj.mj_forward(m, d)
        return r.map.T @ d.qfrc_bias

    weight = at(r.full) - at(r.empty)
    pull = force(r, q, r.scorer)
    np.testing.assert_allclose(weight, pull, atol=1.0e-10, rtol=0)
    return np.round(weight, 7).tolist()


def motion(r, q, states, record, result):
    p, R = r.pose(q)
    start = states[::15]
    x, M = zip(*(r.pose(y) for y in np.vstack([start, states[-200:]])), strict=True)
    pos = 1000 * (np.asarray(x) - p)
    ori = Rotation.from_matrix(np.asarray(M) @ R.T)
    goal = np.array(record["motion_mm"])
    angle = Rotation.from_rotvec(0.65 * np.cross([0.0, 0.0, 1.0], record["v"]))
    worst = max(np.linalg.norm(pos[-200:] - goal, axis=1))
    tilts = np.rad2deg((ori[-200:] * angle.inv()).magnitude())
    np.testing.assert_allclose(
        [worst, max(tilts)], [result["mm"], result["deg"]], atol=1.0e-9, rtol=0
    )
    return np.round(
        np.column_stack((pos[: len(start)], ori[: len(start)].as_rotvec())), 6
    ).tolist()


def audit(row, folder):
    e = event_data(row, folder)
    out = {"seed": row["seed"]}
    for arm in ("load", "pull"):
        assert (
            e[arm]["alarm"] == row[arm]["alarm"]
            and e[arm]["estimate"] == row[arm]["estimated"]
        )
        out[arm + "_signal"] = e[arm]["signal"]
    r = Machine(row["seed"], row["axes"])
    with np.load(folder / f"{row['seed']}.npz") as d:
        for tag in ("load_probe", "pull_probe", "load_sweep", "final_qv"):
            if tag in d:
                assert d[tag].shape[1] == 2
        q = d["switch_q"]
        out["weight"] = static(r, q)
        for arm, field in [("final", "trace"), ("equal", "control")]:
            key = arm + "_states"
            if key in d:
                out[field] = motion(
                    r,
                    q,
                    d[key],
                    row,
                    row["final"] if arm == "final" else row["equal"]["result"],
                )
        a = r.path
        index = row["anchor"]
        out["gain_true"] = np.round(d["true_kp"][a] / d["true_kp"][index], 7).tolist()
        out["gain_fit"] = np.round(
            d["effective_k"][a] / d["effective_k"][index], 7
        ).tolist()
    return out


if __name__ == "__main__":
    arg = argparse.ArgumentParser()
    arg.add_argument("folder", type=Path)
    arg.add_argument("out", type=Path)
    args = arg.parse_args()
    data = json.loads(Path(__file__).with_name("blind.json").read_text())
    rows = [audit(r, args.folder) for r in data]
    print(
        len(rows),
        "paired static fields and event timelines checked,",
        sum("trace" in r for r in rows),
        "deliveries attempted or replayed",
    )
    args.out.write_text(json.dumps(rows, separators=(",", ":"), allow_nan=False) + "\n")
