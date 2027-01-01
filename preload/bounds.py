"""Optimal number of loaded intervals in the two-world, scalar rest relaxation."""

from math import ceil


def late_count(light, heavy, k, goal=20.0, eps=1.0, tube=20.0):
    """Opposite-end family. Length arguments use any one consistent unit."""
    if not (0 < light < heavy < 1 / k < 1 and tube >= eps and 0 <= eps < goal):
        raise ValueError("outside two positive-gain modes")
    f, g, d = 1 / light - 1, 1 / heavy - 1, k - 1
    ordinary = g / f
    assisted = (g - d) / (f - d)
    required = max(0.0, goal - eps - ordinary * (goal + eps))
    room = goal + 2 * tube
    stroke = required / (ordinary - assisted)
    return ceil(stroke / room), stroke, ordinary, assisted


def witness(light, heavy, k, goal=20.0, eps=1.0, tube=20.0):
    """Exact stroke allocation in projected space. Both coordinates share one command."""
    n, total, a, b = late_count(light, heavy, k, goal, eps, tube)
    u = v = 0.0
    yield u, v
    for _ in range(n):
        v += a * (goal + tube - u)
        u = goal + tube
        yield u, v
        u -= total / n
        v -= b * total / n
        yield u, v
    yield goal + eps, v + a * (goal + eps - u)
