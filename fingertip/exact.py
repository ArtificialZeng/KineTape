"""Noiseless query construction and tiny integer witnesses. Separate from the policy."""

from itertools import permutations

import numpy as np
from scipy.spatial.transform import Rotation


def point(x, order, angular, centers, delta):
    """Apply the chain in reverse evaluation order, with all lines at the reference."""
    for i in reversed(order):
        x = centers[i] + Rotation.from_rotvec(delta[i] * angular[i]).apply(
            x - centers[i]
        )
    return x


def recover(x, minus, plus, step):
    """Recover lines from symmetric sightings with 0 < step * gain < pi."""
    # chord = sin(angle) axis x radius. sag = (1-cos(angle)) radius.
    chord = (plus - minus) / 2
    sag = x - (plus + minus) / 2

    def norm(a):
        return np.linalg.norm(a, axis=1, keepdims=True)

    axis = np.cross(sag, chord)
    if np.any(norm(axis) < 1e-16):
        raise ValueError("invisible or too ill-conditioned at this reference")
    angle = 2 * np.arctan2(norm(sag), norm(chord))
    radius = sag / (2 * np.sin(angle / 2) ** 2)
    return axis / norm(axis) * angle / step, x - radius


def decode(x, minus, plus, step, delta, mixed, atol=1.0e-9):
    """Return all orders compatible with the one mixed observation. Small n only."""
    w, c = recover(x, minus, plus, step)
    matches = [
        o
        for o in permutations(range(len(w)))
        if np.linalg.norm(point(x, o, w, c, delta) - mixed) <= atol
    ]
    return w, c, matches


def generator(w, j):
    """Homogeneous generator at the origin. Its last column is endpoint velocity."""
    a, b, c = w
    x, y, z = j
    return np.array(
        [[0, -c, b, x], [c, 0, -a, y], [-b, a, 0, z], [0, 0, 0, 0]], dtype=int
    )


def derivative(axes, order, powers):
    """Derivative of a product of exponentials at zero, for endpoint zero."""
    y = np.array([0, 0, 0, 1], dtype=int)
    for i in reversed(order):
        for _ in range(powers[i]):
            y = axes[i] @ y
    return y[:3]


def witness(degree):
    x, y, z = np.eye(3, dtype=int)
    if degree == 3:
        return (generator(x, y), generator(y, x)), (1, 2)
    if degree == 4:
        return (generator(x, 0 * x), generator(y, 0 * x), generator(x, z)), (1, 1, 2)
    raise ValueError("degree 3 or 4")
