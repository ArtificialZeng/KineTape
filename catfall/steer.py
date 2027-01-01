"""Choose a simultaneous tip displacement and synthesize a turn using idle slides."""

import numpy as np
from scipy.linalg import null_space

from spindle.policy import Wait

from .motion import HZ, smooth


def terminal(e, q0, goal):
    paths = e.paths
    cargo = paths[e.tip]
    leaves = sorted(set(range(len(q0))) - set(e.parent))
    masks = paths[leaves].astype(float)
    dock = 1 + (cargo * e.axes) @ q0
    if abs(dock) < 0.08:
        raise Wait("radius")
    desired = np.where(np.array(leaves) == e.tip, goal, -goal)
    a = masks * e.axes
    design = np.vstack((a.real, a.imag))
    b = desired * dock
    plain = np.linalg.lstsq(design, np.r_[b.real, b.imag], rcond=1.0e-9)[0]
    # For normalized endpoint error the capture radius depends on the same
    # uncertain axes. Reuse its derivative instead of charging independent errors.
    real, imag = np.split(e.factor, 2)
    j = real + 1j * imag
    w = ((masks[:, :, None] * j).transpose(0, 2, 1)).reshape(-1, len(q0))
    c = (desired[:, None] * ((q0 * cargo) @ j)).ravel()
    kernel = null_space(design)
    mat = np.vstack([w.real, w.imag])
    damp = 0.04 * np.linalg.norm(mat) / np.sqrt(len(q0))
    rr = np.vstack((mat, np.eye(len(q0)) * damp))
    rhs = np.r_[c.real, c.imag, np.zeros(len(q0))]
    better = (
        plain
        + kernel @ np.linalg.lstsq(rr @ kernel, rhs - rr @ plain, rcond=1.0e-10)[0]
    )
    options = []
    for alpha in np.linspace(0.0, 1.0, 9):
        step = plain + (better - plain) * alpha
        end = step + q0
        if max(abs(end)) > 0.92:
            continue
        delta = (masks * step - desired[:, None] * (cargo * q0)) @ j
        risk = max(abs(a @ step - b) + 4 * np.linalg.norm(delta, axis=1)) / abs(dock)
        options.append((float(risk), end))
    if not options:
        raise Wait("range")
    return min(options, key=lambda item: item[0])


def geometry(e, q):
    z = e.z
    inertia = 1 + 2 * q @ e.lin.real + q @ z.real @ q
    numerator = e.lin.imag + q @ z.imag
    grad = 2 * (e.lin.real + z.real @ q)
    curvature = (
        -2 * z.imag / inertia
        + (np.outer(grad, numerator) - np.outer(numerator, grad)) / inertia**2
    )
    return inertia, numerator, curvature


def predict(e, points):
    # Integrate the learned mechanical connection on a polygon.
    x = 0.5 * (points[1:] + points[:-1])
    dx = np.diff(points, axis=0)
    den = 1 + 2 * x @ e.lin.real + np.sum((x @ e.z.real) * x, axis=1)
    num = e.lin.imag + x @ e.z.imag
    return float(-np.sum(np.sum(num * dx, axis=1) / den))


def plane(e, q, idle=True):
    _, _, f = geometry(e, q)
    room = 0.995 - abs(q)
    if idle:
        projection = np.eye(len(q))[:, ~e.paths[e.tip]]
    else:
        cargo = room * e.paths[e.tip] * e.axes
        projection = null_space(np.vstack((cargo.real, cargo.imag)))
    basis = room[:, None] * projection
    g = basis.T @ f @ basis
    # The leading skew plane maximizes small-loop phase in scaled motor space.
    left, s, right = np.linalg.svd(g)
    if s[0] < 1.0e-6:
        raise Wait("steering")
    return basis @ left[:, 0], basis @ right[0], s[0]


def circle(a, b, theta):
    return np.outer(np.cos(theta), a) + np.outer(np.sin(theta), b)


def turn(e, q, remaining, idle=True):
    a, b, power = plane(e, q, idle)
    b = b * np.sign(remaining)
    ring = circle(a, b, np.linspace(0, 2 * np.pi, 101))

    def phase(r):
        return predict(e, q + r * ring)

    r = 0.89
    if abs(phase(r)) > abs(remaining):
        lo, hi = 0.0, r
        for _ in range(14):
            r = (lo + hi) / 2
            if abs(phase(r)) < abs(remaining):
                lo = r
            else:
                hi = r
    cycle = 3.5
    t = np.arange(1, int((cycle + 1.8) * HZ) + 1) / HZ
    envelope = smooth(t / 0.90) * smooth((cycle + 1.8 - t) / 0.90)
    # Smooth acceleration ramps at either end of the circular stroke.
    z = np.clip((t - 0.90) / cycle, 0, 1)
    theta = 2 * np.pi * (z - np.sin(2 * np.pi * z) / (2 * np.pi))
    path = q + r * envelope[:, None] * circle(a, b, theta)
    return path, phase(r), power
