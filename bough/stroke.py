"""Single-port arcs with two or more observable acceleration transitions."""

import numpy as np

from glide.drive import METER

STEP = 0.02
ACC = 13.0


def strokes(n, goal, sense):
    """sense returns only the measured holding efforts and one tracked point."""
    q = np.zeros(n)
    t = 0.0
    eye = np.eye(n)
    rows = []
    for j in range(n):
        direction = 1 if np.random.default_rng(j + 611).random() < 0.5 else -1
        unit = direction * eye[j]
        xyz = []
        ang = []
        mass = []
        v = 0.0
        prev = 0.0
        length = 0
        for stage, acc in enumerate([ACC, 0.0, -ACC, 0.0]):
            if stage == 1:
                # Extend the forward swing when extrapolation predicts progress.
                step = (xyz[-1] - xyz[0]) / (ACC * (0.12**2) / 2)
                want = (goal - xyz[0]) @ step / max(1.0e-10, step @ step)
                length = int(
                    np.clip(np.rint((want / (ACC * 0.12) - 0.12) / STEP), 5, 9)
                )
            count = (6, length, 6, 0)[stage]
            left, p = sense(q.copy(), v * unit, prev * unit, t)
            right, _ = sense(q.copy(), v * unit, acc * unit, t)
            mass.append((right - left) / (direction * (acc - prev)))
            xyz.append(p)
            ang.append(q[j])
            start = q.copy()
            for h in range(1, count + 1):
                s = h * STEP
                q = start + unit * (v * s + 0.5 * acc * s * s)
                if h < count:
                    _, p = sense(q.copy(), unit * (v + acc * s), acc * unit, t + s)
                    xyz.append(p)
                    ang.append(q[j])
            v += acc * count * STEP
            prev = acc
            t += count * STEP
        rows.append((np.array(ang), np.array(xyz), np.array(mass)))
    return rows, q, t


def ancestry(rows, eps=METER):
    n = len(rows)
    C = np.array([r[2] for r in rows]).transpose(2, 0, 1)
    variation = np.ptp(C, axis=2)
    directed = variation > 4 * eps / ACC + 1e-11
    seen = np.max(abs(C), axis=2) > 2 * eps / ACC + 1e-11
    seen = seen | seen.T | np.eye(n, dtype=bool)
    return directed, seen, variation


def path_ports(rows):
    return [
        i
        for i, (_, xyz, _) in enumerate(rows)
        if np.linalg.norm(xyz[-1] - xyz[0]) > 1.8e-4
    ]


def close(A):
    a = A.copy()
    for k in range(len(a)):
        a |= a[:, k, None] & a[k, None, :]
    return a


def parent(D):
    # Select the unique deepest measured ancestor of each joint.
    cover = D & ~(D.astype(int) @ D > 0)
    return np.array(
        [
            int(col.argmax()) if col.sum() == 1 else (-1 if not col.any() else -2)
            for col in cover.T
        ]
    )


def extensions(D):
    """Enumerate ordered task paths consistent with directed observations."""

    def visit(order, remain):
        if not remain:
            yield tuple(order)
            return
        for j in remain:
            if not D[remain, j].any():
                yield from visit([*order, j], [k for k in remain if k != j])

    yield from visit([], list(range(len(D))))


def tree(D, S, visible, order):
    H = D.copy()
    for j, i in enumerate(order):
        H[visible[i], np.array(visible)[list(order[j + 1 :])]] = True
    # Conditional completion. If the comparable sets are exact, an ancestor
    # has a superset of its descendant's comparable ports.
    for i, j in zip(*np.where(S), strict=True):
        if np.any(S[i] & ~S[j]) and not np.any(S[j] & ~S[i]):
            H[i, j] = True
    return parent(close(H))
