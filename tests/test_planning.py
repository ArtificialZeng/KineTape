"""Independent exhaustive oracle and structural tests for the planner."""

import random

import pytest

from kinetape.planning import optimize


def _score(x, terms):
    return sum(v for care, on, v in terms if (x & care) == on)


def test_random_exhaustive():
    rng = random.Random(421507)
    for k in range(10):
        for _ in range(30):
            terms = []
            for _ in range(rng.randrange(1, 40)):
                care = rng.getrandbits(k)
                terms.append((care, rng.getrandbits(k) & care, rng.randint(-10, 10)))
            mask, score, width = optimize(k, iter(terms))
            optimum = max(_score(x, terms) for x in range(1 << k))
            assert _score(mask, terms) == score == optimum
            assert 0 <= mask < 1 << k
            assert 0 <= width <= k
            assert optimize(k, reversed(terms)) == (mask, score, width)


def test_constants_and_unused_variables():
    assert optimize(0, []) == (0, 0, 0)
    assert optimize(0, [(0, 0, -7), (0, 0, -8)], max_width=0) == (0, -15, 0)
    assert optimize(64, [(1 << 63, 1 << 63, 5)]) == (1 << 63, 5, 1)


def test_bigints_and_negative_optimum():
    a = 10**100
    terms = [(0, 0, -4*a), (1, 1, a), (1, 1, a),
             (1, 0, -a), (2, 2, -a), (2, 0, -2*a)]
    assert optimize(2, terms) == (3, -3*a, 1)


def test_64_bit_connected_chain():
    # Reward disagreement on each adjacent pair. Pin the low bit to 1.
    terms = [(1, 1, 2)]
    for i in range(63):
        terms.extend([(3 << i, 1 << i, 1), (3 << i, 2 << i, 1)])
    assert optimize(64, terms, max_width=2) == (0x5555555555555555, 65, 2)


def test_hub_and_leaves():
    # Eliminating bit zero first would create an unnecessarily large table.
    terms = [(1 | (1 << i), 1 << i, i) for i in range(1, 64)]
    assert optimize(64, terms, max_width=2) == (2**64 - 2, sum(range(64)), 2)


def test_cycle_requires_a_wider_bucket_than_its_inputs():
    terms = [(0b0011, 1, 8), (0b0110, 2, 9), (0b1100, 4, 4), (0b1001, 8, 2)]
    with pytest.raises(ValueError, match="width 3"):
        optimize(4, terms, max_width=2)
    assert optimize(4, terms, max_width=3) == (5, 12, 3)


@pytest.mark.parametrize("k,terms,limit", [
    (-1, [], 1), (1, [], -1), (1, [(-1, 0, 5)], 1),
    (1, [(1, -1, 5)], 1), (2, [(1, 2, -4)], 1), (2, [(4, 0, 2)], 3),
    (64, [(2**64 - 1, 0, 1)], 18),
])
def test_invalid_or_oversized(k, terms, limit):
    with pytest.raises(ValueError):
        optimize(k, terms, max_width=limit)


def test_no_rounding():
    with pytest.raises(TypeError):
        optimize(1, [(1, 0, 0.8)])
