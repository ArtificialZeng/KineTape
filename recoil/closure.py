"""Compensate a closed joint path, including any residual attitude change."""

import numpy as np
from scipy.spatial.transform import Rotation

from .policy import deliver, learn


def discover(n, move, latch):
    quiet = []
    last = None

    def tapped(q):
        nonlocal last
        raw = move(q)
        last = raw[1][-1]
        quiet.append(np.var(raw[2][-80:], axis=0, ddof=1))
        return raw

    m = learn(n, tapped, latch)
    if "J" in m:
        R = m["start"].T @ Rotation.from_quat(last, scalar_first=True).as_matrix()
        theta = m["theta"]
        m["closure"] = (np.eye(3) - R) @ ((1 - theta) * m["c"] + theta * m["p"])
        m["noise"] = np.sqrt(np.mean(quiet))
    return m


def steer(model, goal, move, drift):
    m = model if drift else {**model, "total": model["closure"]}
    ans = deliver(m, goal, move)
    # Diagnostic reserve, not a calibrated confidence bound.
    theta = m["theta"]
    sd = 0.002**2 * np.sqrt(660 * (660**2 - 1) / 12) * m["noise"]
    exposure = len(ans["trace"]) + (24 if drift else 0)
    ans["reserve"] = 3.5 * sd * np.sqrt(exposure) * (1 - theta) / theta
    return ans
