import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.linalg import spsolve


def solve(K, f, lo):
    """Return equilibrium and Kx - f for an SPD M-matrix and lower stops."""
    stiffness = csr_matrix(K, dtype=float)
    load = np.asarray(f, dtype=float)
    floor = np.asarray(lo, dtype=float)
    if (
        load.ndim != 1
        or floor.shape != load.shape
        or stiffness.shape != (load.size, load.size)
    ):
        raise ValueError("Expected square K and matching vectors f and lo")
    if np.any(np.isnan(floor) | np.isposinf(floor)):
        raise ValueError("Floors must be finite or -inf")

    pinned = np.isfinite(floor)
    displacement = np.where(pinned, floor, 0.0)
    while True:
        free = np.flatnonzero(~pinned)
        if free.size == load.size:
            displacement = spsolve(stiffness, load)
            return displacement, stiffness @ displacement - load
        if free.size:
            rows = stiffness[free]
            displacement[free] = 0.0
            rhs = load[free] - rows @ displacement
            displacement[free] = spsolve(rows[:, free], rhs)

        reactions = stiffness @ displacement - load
        release = pinned & (reactions < 0.0)
        if not release.any():
            return displacement, reactions
        pinned[release] = False
