"""Planar response variation and a finite ordinary-sample rank test."""

from fractions import Fraction as F
from itertools import permutations
from math import acos, cos, inf, pi


def minimum_variation(amplitude, span):
    if amplitude <= 0 or not 0 <= span <= pi:
        raise ValueError("positive amplitude and at most a half-turn required")
    return amplitude * (1 - cos(span / 2))


def threshold_arc(amplitude, eta):
    """Strictly exceed the returned angle to separate the constant null."""
    if amplitude <= 0 or eta < 0:
        raise ValueError("invalid bound")
    return 2 * acos(1 - 4 * eta / amplitude) if 4 * eta < amplitude else inf


def determinant(samples):
    """Exact if given nine integers or Fractions. Zero is inconclusive."""
    if len(samples) != 9:
        raise ValueError("need nine equispaced joint coordinates")
    d = [
        x - 2 * y + z
        for x, y, z in zip(samples[:-2], samples[1:-1], samples[2:], strict=True)
    ]
    value = 0
    for p in permutations(range(4)):
        sign = (-1) ** sum(x > y for i, x in enumerate(p) for y in p[i + 1 :])
        value += sign * d[p[0]] * d[p[1] + 1] * d[p[2] + 2] * d[p[3] + 3]
    return value


def certificate():
    # A rational rotation step. A simple harmonic vanishes in the determinant.
    c, s = F(3, 5), F(4, 5)
    x, y = 1, 0
    simple = []
    double = []
    for k in range(9):
        simple.append(2 + 3 * k + x - 2 * y)
        double.append(2 + x - 2 * y + k * (2 * x + y))
        x, y = c * x - s * y, s * x + c * y
    assert determinant(simple) == 0
    observed = determinant(double)
    # Confluent Vandermonde factorization for slopes 2 and 1.
    assert observed == (F(5, 4) * (2 - 2 * c) ** 2) ** 2 * (2 * s) ** 8
    return observed


if __name__ == "__main__":
    print(certificate())
