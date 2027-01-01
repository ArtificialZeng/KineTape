"""The metric bodies compatible with one fitted shape and yaw law."""

from dataclasses import dataclass, replace

import numpy as np

from spindle.policy import Wait
from wake.fit import estimate


@dataclass
class Family:
    model: object
    path: np.ndarray
    w: np.ndarray
    d: np.ndarray
    p0: complex
    p1: complex
    low: float
    high: float

    def point(self, x):
        p = self.p0 + x * self.p1
        theta = self.model.law.added * x / abs(p) ** 2
        return p, theta

    def gain(self, x):
        p, theta = self.point(x)
        return (1 - theta) * p

    def error(self, goal):
        a, b = self.gain(self.low), self.gain(self.high)
        return float(abs(goal) * abs(b - a) / (abs(a) + abs(b)))

    def ruler(self, i, x):
        p, theta = self.point(x)
        return float(
            abs(-self.w[i] * self.d[i] * x - theta * p * self.model.law.cargo[i])
        )

    def select(self, x):
        p, theta = self.point(x)
        h = 1 / theta - 1
        if not 1 < h < 8:
            raise Wait("ratio")
        old = self.model.body
        new = replace(
            old,
            h=h,
            delta=theta * p,
            center=old.center + old.delta - theta * p,
            slopes=self.w - theta * p * self.model.law.cargo,
            score=theta * np.where(self.path, x * self.d, 1 / (x * self.d)),
        )
        return replace(self.model, body=new), h


def family(hist, blocks):
    x = np.vstack([hist.obs] + blocks)
    u = np.vstack([hist.cmds] + hist.moves)
    k, w, d, x0 = estimate(
        hist.root, x, u, hist.acc, hist.contact, hist.weight, family=True
    )
    b = k.law.cargo
    path = hist.contact[2]
    # Project C + D*x onto the one complex line spanned by b.
    C, D = (~path) * w, -path.astype(float) * w * d
    p0, p1 = b.conj() @ np.column_stack([C, D]) / np.vdot(b, b).real
    low = high = x0
    if hist.root.alpha is None and np.linalg.norm(D - b * p1) <= 1e-8 * max(
        1.0, np.linalg.norm(D)
    ):
        theta0 = k.law.added * x0 / abs(p0 + p1 * x0) ** 2
        exponent = np.log2(2 * abs((p0 + p1 * x0) / (p0 + 2 * p1 * x0)) ** 2)
        if abs(abs(exponent) - 1) > 1e-6:
            raise Wait("nonlinear")
        low, high = sorted(
            x0 * (np.array([1 / 7.5, 1 / 2.4]) / theta0) ** (1 / exponent)
        )
    return Family(k, path, w, d, p0, p1, low, high)
