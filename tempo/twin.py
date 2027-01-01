"""Mechanism check. Change only the axis of an unpowered rotor. Fixed hull and goal."""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from .airframe import xml
from .model import exp
from .one import Bench
from .plant import Trial
from .solo import solo


def pair(angle):
    a = np.deg2rad(angle)
    axis = [np.sin(a), 0, np.cos(a)]
    if angle == 90:
        axis = [1, 0, 0]
    W = np.array([[0, 0, 1], axis]).T
    J = np.full(2, 0.00018)
    L = np.eye(3) * (0.001 + J.sum())
    A = np.linalg.solve(L, W * J)
    return {
        "j": J,
        "cross": J,
        "d": np.full(2, 0.014),
        "gains": np.ones(2),
        "W": W,
        "xyz": np.zeros((2, 3)),
        "hull": np.full(3, 0.001),
        "mass": np.full(2, 0.07),
        "A": A,
        "M": np.diag(J) - (W * J).T @ A,
        "lock": L,
        "goal": exp([np.pi / 2, 0, 0]),
    }


class Two(Bench):
    def __init__(self, angle):
        z = pair(angle)
        m = mj.MjModel.from_xml_string(xml(z, 0.001))
        self.f = Trial(2432000, custom=(m, z["goal"]))
        self.f.z = z
        self.live = 0
        self.f.cuts[1] = 0
        self.moves = []
        self.cycles = 0
        self.active = 0.0
        self.trail = []
        self.peaks = np.zeros(2)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    out = p.parse_args().folder
    out.mkdir(exist_ok=True, parents=True)
    rows = []
    for angle in (0, 15, 30, 45, 60, 75, 89, 90):
        b = Two(angle)
        log = solo(b.f.goal, 2, b.execute)
        seed = 2432000 + angle
        row = b.finish(log, out / f"{seed}.npz")
        rows.append(dict(seed=seed, axis_degrees=angle, **row))
    print(json.dumps(rows, indent=2, allow_nan=False))
