"""Compile the three-stage handoff to open-loop forces (SI)."""

import numpy as np


def commands(K, frames, dt=0.001, steps=250, mass=0.034, damping=8.0):
    """U uses only the identified matrix, known servo constants and target frames."""
    x = np.zeros(len(K))
    v = x.copy()
    z = vz = 0.0
    timeline = []
    for a, b in zip(frames, [*frames[1:], frames[-1]]):
        driven = (a[1] > 0) | (b[1] > 0)
        # Include unloaded landing/lifting fingertips during transfer.
        driven |= (a[2] != 0) | (b[2] != 0)
        origin = x.copy()
        initial_z = z
        for j in range(1, steps + 1):
            t = j / steps
            s = t * t * t * (10 + t * (6 * t - 15))
            goal = origin + s * (b[0] - origin)
            target_z = initial_z + s * (max(b[0]) - initial_z)
            next_vz = (target_z - z) / dt
            acceleration = (next_vz - vz) / dt
            load = (a[1] + s * (b[1] - a[1])) * (1 + acceleration / 9.81)
            if np.min(load) < -1.0e-8:
                raise ValueError("unilateral load infeasible")
            elastic = K @ x
            vnew = (mass * v - dt * elastic) / (mass + dt * damping)
            vnew[driven] = (goal[driven] - x[driven]) / dt
            u = elastic + (mass / dt) * (vnew - v) + damping * vnew + load
            u[~driven] = 0.0
            timeline.append(u)
            x += dt * vnew
            v = vnew
            z, vz = target_z, next_vz
    return np.array(timeline)
