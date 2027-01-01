"""Independent numerical check at nominal gain and one alternating corner per tape."""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .rotors import SAMPLES, angle, apply, mechanism, torque
from .words import subsets, task

HERE = Path(__file__).parent


def measure(key, word, path):
    m = mechanism()
    d = mj.MjData(m)
    order = 5 if key == "7" else 2
    level = 0.02 if order == 5 else 0.01
    command = torque(word)
    goal = next(iter(task("turn").values()))
    rows = []
    samples = []
    for ports in subsets(6):
        if len(ports) < order:
            continue
        mask = np.isin(np.arange(6), ports)
        item = {"live": "".join(map(str, ports))}
        for tag, r in [("nominal", 0.0), ("corner", level)]:
            gains = 1 + r * np.array([1.0, -1.0, 1.0, -1.0, 1.0, -1.0])
            x = apply(m, d, command, mask * gains)
            final = Rotation.from_quat(x[-1, 4:8], scalar_first=True).as_matrix()
            item[tag] = {
                "degrees": float(angle(goal.T @ final)),
                "return_rad": float(abs(x[-1, 8:14]).max()),
                "rate": float(abs(x[-1, 14:]).max()),
                "max_rad": float(abs(x[:, 8:14]).max()),
                "rpm": float(abs(x[:, 20:26]).max() * 30 / np.pi),
            }
            samples.append(x[2 * SAMPLES - 1 :: 2 * SAMPLES, 4:14].copy())
        rows.append(item)
    if path:
        path.mkdir(exist_ok=True, parents=True)
        np.savez_compressed(
            path / f"robust{key}.npz",
            word=word,
            torque=command,
            states=np.stack(samples).reshape(len(rows), 2, len(word), 10),
        )
    return {
        "pulses": len(word),
        "seconds": len(command),
        "peak_torque": float(abs(command).max()),
        "rows": rows,
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path)
    args = p.parse_args()
    result = {}
    for key, w in json.loads((HERE / "pulses.json").read_text()).items():
        word = np.array(w, dtype=float)
        word[:, 1] *= 1.0e-12
        result[key] = measure(key, word, args.out)
    (HERE / "stress.json").write_text(
        json.dumps(result, allow_nan=False, indent=2) + "\n"
    )
