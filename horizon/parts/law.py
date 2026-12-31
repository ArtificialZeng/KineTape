from fractions import Fraction
from operator import index


def values(m, b, p=None, weight_d=Fraction(1, 2)):
    """Exact safety probabilities; defaults to maximal gap and equal law odds."""
    m, b = index(m), index(b)
    if m < 3 or b < 0:
        raise ValueError("require m >= 3 and b >= 0")
    marginal = Fraction(1, m) if p is None else Fraction(p)
    weight = Fraction(weight_d)
    if not (0 <= marginal <= 1 and 0 <= weight <= 1):
        raise ValueError("probabilities must lie in [0, 1]")
    singleton = min(m * marginal, m * (1 - marginal) / (m - 1))
    probes = min(b, m - 1)
    common = 1 - marginal
    dispersed = common - singleton * (m - 1) / m
    repaired = dispersed + singleton * (probes + 1) / m
    mixture = (1 - weight) * common + weight * repaired
    return {
        "safe_C": common,
        "safe_D": dispersed,
        "repair_C": common,
        "repair_D": repaired,
        "hidden": mixture,
        "revealed": mixture,
        "probe_gain": weight * singleton * probes / m,
    }
