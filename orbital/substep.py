"""Only the unstable flight from the main block. Keep it scored as a failure."""

import json
from copy import deepcopy
from unittest.mock import patch

import numpy as np
from mujoco.rollout import rollout

from .plant import Carriage
from .policy import carry, start
from .study import ARMS, hold, rms


def test_step(seed=2371039):
    def smaller(m, d, state, u, control_spec):
        m.opt.timestep = 0.001
        x, s = rollout(m, d, state, np.repeat(u, 2, axis=0), control_spec=control_spec)
        # States are at the end of each interval. Attitude is at the start.
        return x[:, 1::2], s[:, ::2]

    out = {"seed": seed}
    r = Carriage(seed, "tip")
    with patch("orbital.plant.rollout", smaller):
        prefix = start(6, r.act, r.guide, r.attach)
        fit = prefix[4]
        out.update(
            theta=fit[2],
            rms_mm=rms(fit[4] - r.positions[0]),
            peak_acceleration=np.abs(prefix[3][2]).max(),
        )
        for arm in ARMS:
            copy = deepcopy(r)
            state, _ = carry(prefix, r.goal, copy.act, arm)
            out[arm] = {"state": state, "hold_mm": max(hold(copy))}
    return out


if __name__ == "__main__":
    print(json.dumps(test_step(), indent=2))
