"""Apply a *single* sequence of torque doublets to a physical balanced-rotor model."""

import json
from pathlib import Path

import mujoco as mj
import numpy as np
from mujoco.rollout import rollout
from scipy.spatial.transform import Rotation

from .words import AXES, compile_table, evaluate, subsets, task

HERE = Path(__file__).parent
SAMPLES = 8


# T=2s per doublet. Each constant-torque half lasts exactly one second.
def mechanism(samples=SAMPLES):
    rotors = "".join(
        f"""
    <body><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
    <joint name="a{i}" type="hinge" axis="{" ".join(map(str, a))}"/></body>"""
        for i, a in enumerate(AXES)
    )
    motors = "".join(f'<motor joint="a{i}"/>' for i in range(6))
    return mj.MjModel.from_xml_string(f"""<mujoco>
    <option integrator="RK4" gravity="0 0 0" timestep="{1 / samples}"/>
    <worldbody><body><freejoint/><inertial pos="0 0 0" mass="3" diaginertia="2 2 2"/>
    {rotors}</body></worldbody><actuator>{motors}</actuator></mujoco>""")


def torque(word):
    j = word[:, 0].astype(int)
    a = -6.0 * word[:, 1, None] * np.eye(6)[j]
    return np.stack([a, -a], axis=1).reshape(-1, 6)


def apply(m, d, command, mask, samples=SAMPLES):
    # The hardware erases the dead inputs. No intermediate observation.
    u = np.repeat(command * mask, samples, axis=0)
    start = np.r_[0.0, m.qpos0, np.zeros(m.nv)]
    out, _ = rollout(m, d, start, u)
    x = out[0]
    if not np.allclose(np.diff(x[:, 0]), 1 / samples, atol=1.0e-9, rtol=0.0):
        raise RuntimeError("Integrator stopped")
    return x


def angle(R):
    return np.rad2deg(Rotation.from_matrix(R).magnitude())


def study(name, path=None):
    table = task(name)
    word = compile_table(table)
    command = torque(word)
    m = mechanism()
    d = mj.MjData(m)
    sets = subsets(6)
    if name == "short":
        sets = [S for S in sets if len(S) >= 5]
    rows = []
    steps = []
    # One fixed direction of gain perturbation. Report a stress example only.
    signs = np.array([1.0, -1.0, 1.0, -1.0, 1.0, -1.0])
    if path:
        path.mkdir(exist_ok=True, parents=True)
    for S in sets:
        mask = np.isin(np.arange(6), S)
        target = table[S if name != "short" else tuple(i for i in S if i < 3)]
        x = apply(m, d, command, mask)
        actual = Rotation.from_quat(x[-1, 4:8], scalar_first=True).as_matrix()
        gain = [
            float(angle(target.T @ evaluate(word, mask, 1 + eps * signs)))
            for eps in (1.0e-4, 1.0e-3, 1.0e-2)
        ]
        rows.append(
            {
                "ports": "".join(map(str, S)),
                "target": Rotation.from_matrix(target).as_rotvec().tolist(),
                "actual": Rotation.from_matrix(actual).as_rotvec().tolist(),
                "degrees": float(angle(target.T @ actual)),
                "ideal": float(angle(target.T @ evaluate(word, mask))),
                "return_rad": float(abs(x[-1, 8:14]).max()),
                "rate": float(abs(x[-1, 14:]).max()),
                "travel": float(abs(x[:, 8:14]).max()),
                "rpm": float(abs(x[:, 20:26]).max() * 30 / np.pi),
                "gain_deg": gain,
            }
        )
        if path:
            steps.append(x[2 * SAMPLES - 1 :: 2 * SAMPLES, 4:14].copy())
    if path:
        np.savez_compressed(
            path / f"{name}.npz", word=word, torque=command, states=np.stack(steps)
        )
    return {
        "pulses": len(word),
        "seconds": len(command),
        "peak_torque": float(abs(command).max()),
        "rows": rows,
    }


if __name__ == "__main__":
    import argparse

    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path)
    args = p.parse_args()
    data = {}
    for name in ("short", "turn", "map"):
        item = study(name, args.out)
        print(
            name, len(item["rows"]), max(e["degrees"] for e in item["rows"]), flush=True
        )
        data[name] = item
    (HERE / "rotors.json").write_text(
        json.dumps(data, indent=2, allow_nan=False) + "\n"
    )
