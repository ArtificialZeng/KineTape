"""A deliberately simple post-hoc baseline using the same active readings."""

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from .control import FINISH
from .survey import turns


def missing(slew, move):
    # Compare the signed travel of every hinge to the last step.
    size = move[-1, :6] - slew[-1, :6]
    ratio = (move[-1, 6:12] - slew[-1, 6:12]) / size
    j = int(np.argmin(ratio))
    return j if ratio[j] < 0.5 else -1


def steer(survey, slew, move, goal):
    j = missing(slew, move)
    data = np.vstack((survey, slew, move))
    q = data[:, 6:12]
    R = turns(data[:, 12:16])
    diff = q[7:] - q[:-7]
    y = Rotation.from_matrix(R[:-7].transpose(0, 2, 1) @ R[7:]).as_rotvec()
    weight = 1.0 / (0.025 + np.sum((q[7:] - q[-1]) ** 2, axis=1))
    J = np.linalg.lstsq(diff * weight[:, None], y * weight[:, None], rcond=1.0e-5)[0].T
    valid = np.arange(6) != j
    base = move[-1, :6].copy()
    if j >= 0:
        base[j] = slew[-1, j]
    delta = Rotation.from_matrix(R[-1].T @ goal).as_rotvec() + J @ (q[-1] - base)
    b = base[valid]
    x = lsq_linear(
        np.vstack((J[:, valid], 0.005 * np.eye(len(b)))),
        np.r_[delta, np.zeros(len(b))],
        bounds=(-0.84 - b, 0.84 - b),
    ).x
    t = np.minimum(1.0, np.arange(FINISH) / 270.0)
    action = np.tile(base, (FINISH, 1))
    action[:, valid] += np.outer(t**3 * (10 - 15 * t + 6 * t * t), x)
    return action
