"""Evaluator only. A different, unknown map at every carrying drive, including the tip."""

import numpy as np
from scipy.spatial.transform import Rotation

from odometer.rig import Gear, spins
from plumb.rig import Machine
from unfold.task import frame


def draw(r, approach, seed, varied=False):
    rng = np.random.default_rng(seed + 1005741)
    o = r.path
    n = len(o)
    a = rng.uniform(0.046, 0.059, n)
    w = rng.uniform(0.084, 0.13, n)
    m = rng.uniform(0.25, 0.45, n) * rng.choice([-1.0, 1.0], n)

    if varied:
        offset = rng.uniform(0.10, 0.146, n)
        width = rng.uniform(0.09, 0.15, n)

    def gear(sign):
        amp = m.copy()
        amp[-1] = sign * abs(m[-1])
        if varied:
            later = Gear(o, offset, width, -0.33 * amp)
            return Gear(o, a, w, 0.67 * amp, later)
        return Gear(o, a, w, amp)

    target = np.zeros(r.n)
    target[o] = rng.uniform(0.092, 0.19, n) * rng.choice([-1.0, 1.0], n)
    target[o[-1]] = rng.choice([-1.0, 1.0]) * rng.uniform(0.19, 0.224)
    p, T = r.pose(approach[0])
    E = frame(np.array([0.0, 0.0, 1.0]), [r.pose(q)[0] for q in approach])
    y, U = r.pose(target)
    return (gear(-1), gear(1)), target, E.T @ (y - p), E.T @ U @ T.T @ E


def primary(start, count):
    seeds = []
    for seed in range(start, start + 20000):
        r = Machine(seed, 6)
        joint = spins(r)
        if len(joint) != 3 or joint[-1] != r.path[-1]:
            continue

        def volume(v):
            return abs(np.linalg.det(v / np.linalg.norm(v, axis=1)[:, None]))

        slide = r.path[r.kind[r.path] == 1]
        if volume(r.W[joint]) >= 0.4 and volume(r.V[slide]) >= 0.18:
            seeds.append(seed)
        if len(seeds) == count:
            return seeds
    raise ValueError("cohort incomplete")


def bound(r, target, gears, tube, steps=8192):
    """Polar-angle lower bound for a common nominal last-axis endpoint, degrees."""
    i, j, k = spins(r)
    assert k == r.path[-1]
    a, b = r.W[i], r.W[j]
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)

    def polar(v):
        return np.arctan2(np.linalg.norm(np.cross(a, v), axis=-1), v @ a)

    R = r.pose(target)[1]
    x = np.linspace(-0.5, 0.5, steps + 1)
    gaps = []
    for g in gears:
        z = g.at(x[:, None])[0][:, -1]
        v = Rotation.from_rotvec(-z[:, None] * r.W[k]).apply(b)
        gaps.append(abs(polar(v @ R.T) - polar(b)))
    lip = np.linalg.norm(r.W[k]) * 1.5
    lower = min(np.maximum(*gaps)) - lip * (0.5 / steps + tube) - 1e-11
    return float(np.rad2deg(max(0.0, lower)))
