"""Small distinct boundary cases. No physics replay or large search."""

from fractions import Fraction as F

import numpy as np
import pytest

from horizon.flow import bounds, dag_diameter, shield
from horizon.separation import windows


def test_nonlive_separator_does_not_split_charges():
    # Two marked arcs in a row separated only by a vertex that is never safe.
    arcs = [(0, 1, True), (1, 2, True), (0, 2, False), (2, 3, True), (2, 3, False)]
    assert dag_diameter(range(4), arcs, 0, 3) == (2, F(1, 2))


def test_different_couplings_and_one_deterministic_override():
    # Two local opportunities, with unbalanced frequencies 1/3 and 2/3.
    H = np.full((3, 2, 2), -1)
    H[0, 0, 1] = H[2, 0, 1] = 0
    observed = windows([[0, 1, 0, 0], [0, 0, 0, 1], [0, 0, 0, 1]], 2)
    assert bounds(H, observed) == (F(2, 3), 1)
    assert shield(H, observed, 1)[1] == (F(1, 3), (3,))
    observed[1][(0, 0)] += 1
    with pytest.raises(ValueError, match="inconsistent"):
        bounds(H, observed)


def test_override_does_not_merge_contexts():
    # The middle symbol records the shared hidden draw. Canceling its own
    # actuation cannot erase what the original observations already reveal.
    H = np.full((4, 2, 2), -1)
    H[0, 0, 1] = H[3, 1, 0] = 0
    obs = windows([[0, 1, 1, 1, 0], [0, 0, 0, 0, 0]], 2)
    assert bounds(H, obs, force={2}) == (F(1, 2), F(1, 2))
