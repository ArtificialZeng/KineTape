"""Exact planar free-translation inverse, with port edges directed away from cargo."""

from dataclasses import dataclass

import numpy as np
from scipy.linalg import eigvalsh

from spindle.policy import ancestry


@dataclass
class Floating:
    parent: np.ndarray
    cargo: np.ndarray
    scale: float
    score: np.ndarray
    theta: float | None

    def target(self, capture, goal):
        """Move the cargo by a fraction of its radius in the rotating COM frame."""
        radius = 1 + self.cargo @ capture
        if abs(radius) < 1.0e-10:
            raise ValueError("zero capture radius")
        z = goal * radius
        jac = np.vstack((self.cargo.real, self.cargo.imag))
        delta = np.linalg.lstsq(jac, [z.real, z.imag], rcond=1.0e-10)[0]
        if abs(self.cargo @ delta - z) > 1.0e-9:
            raise ValueError("unreachable task")
        return np.asarray(capture) + delta

    def member(self, theta=None):
        """Return directed axes in radius units and link masses in payload units.

        A serial path with cargo at one end needs an additional mass constraint.
        The caller is responsible for feasibility of any supplied chain member's
        central inertias and home offsets.
        """
        if theta is None:
            theta = self.theta
        if theta is None or not 0 < theta < 1:
            raise ValueError("a valid payload fraction is needed")
        if self.theta is not None and not np.isclose(theta, self.theta):
            raise ValueError("fraction contradicts observed branches")
        f = self.score / (theta + self.score)
        paths = ancestry(self.parent)
        mass = np.linalg.solve(paths.T, f)
        return -self.cargo / f, np.r_[mass, 1 - mass.sum()] * (1 - theta) / theta


def recover(first, later, tol=1.0e-7):
    """Invert exact normalized momentum coefficients. Tolerances only cover roundoff."""
    l, z = first
    ll, zz = later
    n = len(l)
    if n < 2 or np.any(z.diagonal().real <= 0):
        raise ValueError("insufficient motion dimensions")
    lam = float(eigvalsh(z, zz)[-1])
    a = lam * ll - l
    d = lam * zz - z
    if min(abs(a)) <= tol or min(abs(z.ravel())) <= tol:
        raise ValueError("unresolved pickup or coupling")
    ratio = d / z
    if np.max(abs(ratio.imag)) > tol:
        raise ValueError("inconsistent phases")
    r = ratio.real
    s = np.diag(r)
    if min(s) <= tol:
        raise ValueError("invalid diagonal change")
    up = (r > 0) & (s[:, None] > s[None, :] + tol)
    parent = np.where(
        up.any(0), np.argmin(np.where(up, s[:, None], np.inf), axis=0), -1
    )
    paths = ancestry(parent)
    comparable = paths | paths.T
    distant = r[~comparable]
    theta = -float(np.median(distant)) if distant.size else None
    if theta is not None and not 0 < theta < 1:
        raise ValueError("inconsistent branches")
    predicted = np.where(comparable, np.maximum.outer(s, s), -(theta or 0.0))
    if not np.allclose(r, predicted, rtol=tol, atol=tol):
        raise ValueError("entries disagree about ancestry")
    return Floating(parent, d.diagonal().real / a.conj(), lam, s.copy(), theta)
