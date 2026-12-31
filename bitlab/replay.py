"""Run each of the 65 hypotheses with all 64 bodies sharing a MuJoCo floor."""

import sys
from pathlib import Path

import numpy as np

from benchmarks import probe_native as m

ROOT = Path(__file__).resolve().parents[1]


def run():
    home = np.stack((-0.7 * (m.INDEX % 8), m.LANE_Y), axis=1)
    model = m.world()
    owners = m.owners(model)
    if m.positive_control(model, owners, home) < 1:
        raise RuntimeError("invalid collision control")
    commands = np.load(ROOT / "results/shared_speeds.npz")["schedule"]
    frames = []
    for label in range(65):
        u = np.where(commands, 0.85, 0.35)
        if label:
            u[:, label - 1] = np.minimum(0.48, u[:, label - 1])
        actions = np.vstack((np.full((10, 64), 0.60), np.repeat(u, 4, axis=0)))
        states, report = m.single_world(model, owners, actions, home)
        if report["inter_cart_contact_rows"]:
            raise RuntimeError("unexpected collision")
        frames.append(states[10:, :, 3])
        if label % 8 == 0:
            print(label, flush=True)
    return np.stack(frames)


if __name__ == "__main__":
    np.savez_compressed(sys.argv[1], v=run())
