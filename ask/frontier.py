"""Pointwise minimum reads for the equally spaced test-only family.

Independent exact reads. Use one unit for delta. Gate readings are relative
to g_0. The local callback is the only access to the vector of unknowns.
The output is a station and both observed inputs for its nominal forces.
"""

from fractions import Fraction


def execute(m, eps, read_gate, read_local):
    if m < 2 or not 0 <= eps < 1:
        raise ValueError("need m >= 2 and tolerance in [0,1)")
    g = read_gate()
    if not 0 <= g <= 6 * (m - 1):
        raise ValueError("gate out of range")
    # Between adjacent gate centers only their two stations can win.
    j = min(int(g // 6), m - 2)
    t = g - 6 * j - 4
    a = 1 - eps
    if t <= -a:
        return j, g, read_local(j)
    k = j + 1
    x = read_local(k)
    if t >= a or x <= t + eps:
        return k, g, x
    return j, g, read_local(j)


def uniform_mean(eps):
    """Tolerance in units of delta. Use Fraction for exact rational input."""
    if not 0 <= eps < 1:
        raise ValueError("tolerance out of range")
    return 2 + (1 - Fraction(eps)) ** 2 / 6
