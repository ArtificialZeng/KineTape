"""From measured arm response to a decision about the remaining delivery."""

import numpy as np

from tray.moving import observations, point_fit
from tray.policy import TOL

from .disk import enclosing, vertices

CLOCK = tuple(range(260, 1511, 50))  # milliseconds
RESERVE = 0.001


def bands(law, first, Q, U):
    n = law.body.n
    z, y = observations(law.body, n, law.theta, Q, U)
    # Retain the most recent two weighted summaries. All ports are used.
    Z = z.reshape(5, n, 10)[-2:].mean(axis=0) * first.mass
    b = y.reshape(5, n)[-2:].mean(axis=0) - Z[:, 0]
    eps = 0.002 + 3 * np.sqrt(np.mean(law.res.reshape(-1, n) ** 2, axis=0))
    return Z[:, 1:3], b, eps, z, y


def trimmed(A, b, eps):
    """Best weighted squared loss after dropping exactly one port."""
    H = A / eps[:, None]
    y = b / eps
    choices = []
    for i in range(len(A)):
        use = np.arange(len(A)) != i
        x, _, rank, _ = np.linalg.lstsq(H[use], y[use], rcond=None)
        if rank == 2:
            choices.append((np.linalg.norm(H[use] @ x - y[use]), x))
    return min(choices, key=lambda pair: pair[0])[1]


def read(law, first, Q, U, previous, last):
    A, b, eps, z, y = bands(law, first, Q, U)
    pts = vertices(A, b, eps)
    x, r = enclosing(pts)
    row = {
        "A": A,
        "b": b,
        "eps": eps,
        "center": x,
        "radius": None if x is None else r,
        "status": "wait",
    }
    if x is not None:
        # A zero correction must also cover every surviving load position.
        gap = float(np.linalg.norm(pts - first.local, axis=1).max())
        row["keep_radius"] = gap
        if gap <= TOL - RESERVE:
            row["status"] = "keep"
        elif (
            r <= TOL - RESERVE
            and np.linalg.norm(x - first.local) > r + RESERVE
            and previous is not None
            and previous["center"] is not None
        ):
            drift = np.linalg.norm(x - previous["center"])
            row["drift"] = drift
            if max(r, previous["radius"]) + drift <= TOL - RESERVE:
                row["status"] = "correct"
    if last:
        row["old"], row["defect"] = point_fit(z, y)
        row["trim"] = trimmed(A, b, eps)
        row["all"] = np.linalg.lstsq(A / eps[:, None], b / eps, rcond=None)[0]
    return row
