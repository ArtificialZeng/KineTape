"""Read coaxial inertia couplings from the ordinary unloaded approach."""

import numpy as np
from scipy.spatial.transform import Rotation

from fingertip.identify import blocks
from fingertip.policy import coordinates
from glide.drive import DT
from sweep.weak import difference, windows

EDGE = 0.0004


def coefficients(body, q, u, ix, off):
    # The first three derivative columns transport the home point.
    _, J, *_ = blocks(coordinates(body), q[:, ix][:, body.motors])
    R = J[:, :, :3]
    spin = (
        Rotation.from_matrix(R[:-1].transpose(0, 2, 1) @ R[1:]).as_rotvec()[:, 2] / DT
    )
    alpha = np.diff(spin) / DT
    z, v, a = difference(q[:, off])
    H = windows(len(z), width=150, stride=20)
    A = H @ np.column_stack([alpha, a, v, np.ones(len(z))])
    B = H @ u[1:, off]
    C, _, rank, _ = np.linalg.lstsq(A, B, rcond=None)
    if rank < A.shape[1]:
        raise ValueError("deficient excitation")
    M = C[1 : 1 + len(off)]
    return C[0], 0.5 * (M + M.T), np.std(A @ C - B, axis=0)


def recover(c, M, gain=None, threshold=EDGE):
    """Enumerate remaining parent alternatives, without a rotor gain prior.

    Parent -1 is the carrier. A known load path can orient an ambiguous pair.
    """
    n = len(c)
    edge = abs(M) > threshold
    np.fill_diagonal(edge, False)
    if np.any(abs(c) < 1.0e-12):
        raise ValueError("missing carrier coupling")
    parents = np.full(n, -1, dtype=int)
    pairs = []

    def visit(unseen, anchor):
        while unseen:
            group = {min(unseen)}
            while True:
                add = {j for j in unseen - group if any(edge[i, j] for i in group)}
                if not add:
                    break
                group.update(add)
            unseen -= group
            if len(group) == 2:
                i, j = sorted(group)
                if gain is None or gain[i] == gain[j] == 0:
                    pairs.append((anchor, i, j))
                    continue
                if gain[i] == 0 or (gain[j] != 0 and c[i] / gain[i] < c[j] / gain[j]):
                    i, j = j, i
                parents[i] = anchor
                parents[j] = i
                continue

            def dispersion(i, group=group):
                row = [M[i, j] / c[j] for j in group - {i}]
                return np.ptp(row) / max(abs(np.mean(row)), 1.0e-10) if row else 0.0

            possible = [
                i for i in sorted(group) if all(edge[i, j] for j in group - {i})
            ]
            if not possible:
                raise ValueError("no universal ancestor")
            root = min(possible, key=dispersion)
            parents[root] = anchor
            visit(group - {root}, root)

    visit(set(range(n)), -1)
    choices = [parents]
    for anchor, i, j in pairs:
        updated = []
        for p in choices:
            for a, b in ((i, j), (j, i)):
                t = p.copy()
                t[a] = anchor
                t[b] = a
                updated.append(t)
        choices = updated
    return choices


def path(c, gain):
    ids = np.flatnonzero(gain)
    if not len(ids) or np.any(c[ids] / gain[ids] <= 0):
        raise ValueError("inconsistent active gain")
    return ids[np.argsort(-c[ids] / gain[ids])]
