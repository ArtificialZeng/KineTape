"""Output-only control. The sensor is a single orientation at a requested endpoint."""

import warnings
from itertools import product

import numpy as np
from scipy.spatial.transform import Rotation

from chorus.words import halves, invert

READ = 0.4
STOP = 0.15


def schedule(n):
    """Merge disjoint groups. Each unordered pair is visited once."""
    groups = [(i,) for i in range(n)]
    while len(groups) > 1:
        merged = []
        for i in range(0, len(groups) - 1, 2):
            a, b = groups[i : i + 2]
            yield a, b
            merged.append(a + b)
        if len(groups) % 2:
            merged.append(groups[-1])
        groups = merged


def angle(R):
    return float(np.rad2deg(Rotation.from_matrix(R).magnitude()))


def turn(x):
    return Rotation.from_rotvec(x).as_matrix()


def product_matrix(axes, word):
    Q = np.eye(3)
    for j, a in word:
        Q = Q @ turn(axes[j] * a)
    return Q


def frame(i, j, axes):
    """Synthesize a rotation axis perpendicular to x by conjugation."""
    x, y = axes[i], axes[j]
    prefix = []
    if abs(x @ y) > 0.7:
        prefix = [(j, np.pi)]
        y = turn(np.pi * y) @ x
        k = i
    else:
        k = j
    c = (x @ y) ** 2
    if c >= 0.5:
        raise ValueError("Pair outside supported axis separation")
    beta = np.arccos(-c / (1 - c))
    word = prefix + [(k, beta)] + invert(prefix)
    z = turn(beta * y) @ x
    return np.column_stack((x, z, np.cross(x, z))), word


def gate(i, j, Q, columns):
    """An arbitrary turn if both work. Zero signed input on each port."""
    mag = np.linalg.norm(columns, axis=1)
    if min(mag[i], mag[j]) < 0.65:
        return []
    axes = columns / np.maximum(mag, 1e-12)[:, None]
    if abs(axes[i] @ axes[j]) > 0.9:
        return []

    def euler(R, first, second):
        F, w = frame(first, second, axes)
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
            a, b, c = Rotation.from_matrix(F.T @ R @ F).as_euler("XYX")
        return [(first, a)] + w + [(first, b)] + invert(w) + [(first, c)]

    U, V = halves(Q)
    A, B = euler(U, i, j), euler(V, j, i)
    return [(k, float(a / mag[k])) for k, a in A + B + invert(A) + invert(B)]


def run(n, goal, send, read, known=None, mode="merge"):
    """Start at identity. Issue commands even on failed ports. No fault input."""
    columns = np.zeros((n, 3)) if known is None else known.copy()
    seen = np.full(n, known is not None)
    R = np.eye(3)
    report = []
    nodes = list(schedule(n))
    for h, (left, right) in enumerate(nodes):
        before = R
        close = []
        for j in left + right:
            if not seen[j]:
                send([(j, READ)])
                Q = read("learn")
                columns[j] = Rotation.from_matrix(R.T @ Q).as_rotvec() / READ
                seen[j] = True
                R = Q
                close.insert(0, (j, -READ))
        # Restore each live port's probe impulse after the goal motion.
        goal_move = (
            R.T
            @ (before if mode == "ignore" else np.eye(3))
            @ goal
            @ product_matrix(columns, close).T
        )
        pairs = list(product(left, right))
        if mode == "single":
            pairs = pairs[:1]
        word = [p for i, j in pairs for p in gate(i, j, goal_move, columns)] + close
        if word:
            send(word)
        node = {"left": left, "right": right, "pulses": len(word) + len(close)}
        report.append(node)
        if h + 1 == len(nodes):
            break
        Q = read("check")
        node["gap"] = angle(Q.T @ goal)
        if node["gap"] <= STOP:
            break
        R = Q
    return columns, report
