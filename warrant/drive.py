"""Physical rig and task progression. No observations of the cargo during control."""

import numpy as np
from scipy.spatial.transform import Rotation

from screw.drive import Servo
from screw.infer import regressors

from .path import arrange


def transit(r, start, end, duration, rate, received, prior=None, theta=None):
    k, path = arrange(start, end, duration, round(duration * rate) + 1, prior, theta)
    q = np.zeros(r.n) if received else None
    values = np.array([r.measure(*x, q=q) for x in zip(*path)])
    return k, regressors(*path), values


class Station:
    """Chosen gravity direction, a brake reading and feedback on motor position."""

    def __init__(self, r, up):
        self.r = r
        self.servo = Servo(r, up)
        self.up = up

    def read(self, cmd):
        q, _ = self.servo.drive(cmd)
        R = Rotation.align_vectors([[0.0, 0.0, 1.0]], [self.up])[0].as_matrix()
        raw = self.r.measure(R, *np.zeros((5, 3)), q)
        # Brakes arrest the remaining velocity at the measured configuration.
        self.servo.v[:] = 0.0
        return q, raw[6:]

    def finish(self, cmd):
        self.servo.drive(cmd)
        return self.servo.hold(cmd)
