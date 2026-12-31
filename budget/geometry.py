"""Optimal angular-momentum ambiguity on a pure turn about a missing axis."""

from dataclasses import dataclass
from math import isfinite, pi, sqrt

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Decision:
    angle: float
    cap: float
    common_length: float
    axial_travel: float
    radius: float
    duration: float

    @property
    def measure_again(self):
        return self.axial_travel > 0.0

    @property
    def integrated_momentum_radius(self):
        return self.radius * self.axial_travel

    @property
    def peak_moment_floor(self):
        return 4 * self.integrated_momentum_radius / self.duration**2


def decide(angle, cap, radius, duration):
    """Post-query decision. Angles in radians. Require a nontrivial interval."""
    if not all(map(isfinite, [angle, cap, radius, duration])):
        raise ValueError("nonfinite input")
    if not (0 <= angle <= pi and radius > 0 and duration > 0):
        raise ValueError("expected a principal angle, positive radius and time")
    if cap < angle:
        raise ValueError("infeasible even with complete information")
    d = sqrt(angle * (4 * pi - angle))
    x = 0.0 if cap >= d else min(angle, (d - cap) * (d + cap) / (4 * pi - 2 * angle))
    return Decision(angle, cap, d, x, radius, duration)


def curve(decision, normal, phase):
    """Rotation, body velocity and acceleration with respect to scalar phase.

    The rotation is relative to the start. For a clock s(t), convert the last
    two outputs via w*s' and a*(s')^2 + w*s''. When x>0 this is a nominal
    frontier witness only. Exact execution would need another observation.
    """
    n = np.asarray(normal, float)
    if n.shape != (3,) or not np.isfinite(n).all() or not np.linalg.norm(n):
        raise ValueError("invalid normal")
    n = n / np.linalg.norm(n)
    e = np.cross(n, np.eye(3)[np.argmin(abs(n))])
    e /= np.linalg.norm(e)
    s = np.atleast_1d(phase).astype(float)
    if s.ndim != 1 or not np.all((s >= 0) & (s <= 1)):
        raise ValueError("phase outside [0, 1]")
    theta, x = decision.angle, decision.axial_travel
    beta = theta - x
    h = sqrt(beta * (4 * pi - beta))
    k = 2 * pi - theta
    left = Rotation.from_rotvec(s[:, None] * (h * e + (k + x) * n))
    right = Rotation.from_rotvec(-s[:, None] * (k * n))
    w = h * right.inv().apply(e) + x * n
    return (left * right).as_matrix(), w, k * np.cross(n, w)


def trajectory(decision, normal, times):
    """Rest-to-rest quintic timing. No claim of optimal peak effort."""
    T = decision.duration
    t = np.asarray(times, float) / T
    if not np.all((t >= 0) & (t <= 1)):
        raise ValueError("time outside planned interval")
    s = t**3 * (10 - 15 * t + 6 * t**2)
    v = (30 * t**2 * (1 - t) ** 2 / T).reshape(-1, 1)
    a = (60 * t * (1 - t) * (1 - 2 * t) / T**2).reshape(-1, 1)
    R, w, dw = curve(decision, normal, np.clip(s, 0, 1))
    return R, w * v, dw * v**2 + w * a
