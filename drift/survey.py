"""Close the first three pointing loops using local angle and encoder increments."""

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from weave.identify import sweep
from weave.policy import join

LEG = 1090


def turns(att):
    return Rotation.from_quat(att, scalar_first=True).as_matrix()


def desired(history, goal, base):
    q, att, _ = join(history)
    R = turns(att)
    dq = q[7:] - q[:-7]
    dr = Rotation.from_matrix(R[:-7].transpose(0, 2, 1) @ R[7:]).as_rotvec()
    w = 1.0 / (0.14 + np.sum((q[7:] - q[-1]) ** 2, axis=1))
    J = np.linalg.lstsq(dq * w[:, None], dr * w[:, None], rcond=1.0e-5)[0].T
    err = Rotation.from_matrix(R[-1].T @ goal).as_rotvec() + J @ (q[-1] - base)
    n = len(base)
    dx = lsq_linear(
        np.vstack((J, 0.018 * np.eye(n))),
        np.r_[err, -0.005 * base],
        bounds=(-0.54 - base, 0.54 - base),
    ).x
    return np.clip(base + dx, -0.54, 0.54)


def survey(n, goals, play, amplitude=0.306):
    history = []
    actions = []
    base = np.zeros(n)
    for i, goal in enumerate(goals):
        excitation = sweep(932 + i, n, size=605, amplitude=amplitude, rate=8.5)[:605]
        for lo, hi in zip([0, 300, 621, 762, 883], [300, 621, 762, 883, LEG]):
            x = desired(history, goal, base) if history else base
            t = np.minimum(1.0, np.arange(hi - lo)[:, None] / 65)
            u = base + (x - base) * t * t * (3 - 2 * t)
            if lo < len(excitation):
                u[: len(excitation[lo:hi])] += excitation[lo:hi]
            actions.append(u)
            history.append(play(u))
            base = x
    return join(history), np.vstack(actions)
