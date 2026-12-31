"""Instantaneous inverse dynamics in motor coordinates, without a physics engine."""

from dataclasses import dataclass

import numpy as np

from .sense import Frame, norm


@dataclass
class Moving(Frame):
    velocity: np.ndarray
    next_velocity: np.ndarray


def cross_error(a, da, b, db):
    return da * (norm(b) + db) + norm(a) * db


def dynamic(body, f):
    """Gravity, translational inertia, spherical link inertia, and passive terms."""
    v = f.velocity
    acc = (f.next_velocity - v) / 0.001
    state = body.measure(f)
    _, r, _, _, er, _ = state
    J, dJ = body.jacobian(state)
    size = body.n + 1
    Z = np.zeros_like(J)
    dZ = np.zeros_like(dJ)
    for i, j, m, kind, w, vel, ew, ev in body.edges:
        Z[:, :, m] = (r[i] @ w) * body.desc[m, :, None]
        dZ[m] = (ew + er[i] * norm(w)) * body.desc[m]
    # Sum contributions distal to proximal along each marker's own path.
    a = J @ acc
    a[:, 2] += 9.81
    alpha = Z @ acc
    da = abs(acc) @ dJ
    dalpha = abs(acc) @ dZ
    u = np.zeros((size, 3))
    omega = u.copy()
    du = np.zeros(size)
    domega = du.copy()
    for m in reversed(body.motors):
        speed = J[:, :, m] * v[m]
        spin = Z[:, :, m] * v[m]
        ds = dJ[m] * abs(v[m])
        dw = dZ[m] * abs(v[m])
        a += np.cross(spin, speed + 2 * u)
        da += cross_error(spin, dw, speed + 2 * u, ds + 2 * du)
        alpha += np.cross(spin, omega)
        dalpha += cross_error(spin, dw, omega, domega)
        u += speed
        du += ds
        omega += spin
        domega += dw
    # One column per marker mass, one per port spring. Known motor armature,
    # joint damping (implicit) and isotropic rotational inertia per link.
    M = np.einsum("bcm,bc->mb", J, a)
    dM = dJ * (norm(a) + da) + norm(J.transpose(2, 0, 1)) * da
    dI = dZ * (norm(alpha) + dalpha) + norm(Z.transpose(2, 0, 1)) * dalpha
    known = (
        0.024 * acc + 27 * f.next_velocity + 0.0007 * np.einsum("bcm,bc->m", Z, alpha)
    )
    radius = 0.26 * dM.sum(1) + 0.0007 * dI.sum(1) + body.lim.meter + 1e-8
    return np.c_[M[:, 1:], np.diag(f.q)], radius, f.u - known
