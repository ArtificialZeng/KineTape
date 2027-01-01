"""Compile any table of rotations on surviving subsets of size at least two."""

import warnings
from itertools import combinations

import numpy as np
from scipy.spatial.transform import Rotation

PHI = (1 + np.sqrt(5.0)) / 2
AXES = np.array(
    [[0, 1, PHI], [0, 1, -PHI], [1, PHI, 0], [1, -PHI, 0], [PHI, 0, 1], [PHI, 0, -1]]
) / np.sqrt(1 + PHI**2)


def subsets(n):
    return [S for k in range(2, n + 1) for S in combinations(range(n), k)]


def invert(word):
    return [(j, -a) for j, a in reversed(word)]


def halves(R):
    """Half turns whose commutator is R, including rotations near pi."""
    v = Rotation.from_matrix(R).as_rotvec()
    angle = np.linalg.norm(v)
    axis = v / angle if angle > 0 else np.array([0.0, 0.0, 1.0])
    a = np.cross(axis, np.eye(3)[np.argmin(abs(axis))])
    a /= np.linalg.norm(a)
    b = Rotation.from_rotvec(-0.25 * v).apply(a)
    return 2 * np.outer(a, a) - np.eye(3), 2 * np.outer(b, b) - np.eye(3)


def euler(pair, R):
    """Five signed rotations about a pair of the six icosahedral axes."""
    i, j = pair
    x, v = AXES[[i, j]]
    c = x @ v
    angle = np.arccos(-c * c / (1.0 - c * c))
    y = Rotation.from_rotvec(angle * v).apply(x)
    frame = np.column_stack([x, y, np.cross(x, y)])
    with warnings.catch_warnings():
        # At an Euler singularity SciPy fixes the redundant angle to zero.
        warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
        a, b, g = Rotation.from_matrix(frame.T @ R @ frame).as_euler("XYX")
    return [(i, a), (j, angle), (i, b), (j, -angle), (i, g)]


def gate(S, R):
    """Emit R if every input in S works. Emit identity otherwise."""
    A, B = halves(R)
    if len(S) == 2:
        left, right = euler(S, A), euler(S, B)
    else:
        k = len(S) // 2
        left = gate(S[: max(k, 2)], A)
        right = gate(S[k:], B)
    return left + right + invert(left) + invert(right)


def compile_table(targets):
    """Triangular correction in increasing cardinality. Preserve product order."""
    order = sorted(targets, key=lambda s: (len(s), s))
    outputs = {S: np.eye(3) for S in order}
    word = []
    for S in order:
        if len(S) < 2 or S != tuple(sorted(set(S))) or min(S) < 0 or max(S) >= 6:
            raise ValueError(
                "Expected a sorted subset of 0,...,5 with at least two ports"
            )
        correction = outputs[S].T @ targets[S]
        word += gate(S, correction)
        for T in order:
            if set(S).issubset(T):
                outputs[T] = outputs[T] @ correction
    return np.array(word)


def evaluate(word, mask, gain=None):
    """Ideal group product. A dropped torque pulse contributes identity."""
    if gain is None:
        gain = np.ones(6)
    j = word[:, 0].astype(int)
    live = mask[j]
    angles = word[:, 1] * gain[j]
    R = np.eye(3)
    for M in Rotation.from_rotvec(AXES[j] * angles[:, None]).as_matrix()[live]:
        R = R @ M
    return R


def task(name):
    if name == "map":
        targets = Rotation.random(57, random_state=71006).as_matrix()
        return dict(zip(subsets(6), targets, strict=True))
    axis = np.array([1.0, 2.0, 3.0])
    R = Rotation.from_rotvec(np.deg2rad(37.0) * axis / np.linalg.norm(axis)).as_matrix()
    if name not in ("turn", "short"):
        raise ValueError(name)
    return dict.fromkeys(subsets(3 if name == "short" else 6), R)
