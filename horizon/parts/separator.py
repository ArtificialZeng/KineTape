"""Sharp bounds for arbitrary binary events. factorial2 is E[N*(N-1)]."""

from math import fsum, isfinite


def _interval(lower, upper):
    if lower > upper + 1e-12:
        raise ValueError("inconsistent event moments")
    return lower, max(lower, upper)


def moment_bounds(m, mean, factorial2):
    """Union bounds using only the event count limit and two moments."""
    mean, factorial2 = float(mean), float(factorial2)
    if not 0 <= mean <= m or not isfinite(factorial2) or factorial2 < 0:
        raise ValueError("invalid event moments")
    if mean == 0:
        if factorial2 != 0:
            raise ValueError("zero mean requires zero factorial moment")
        return 0.0, 0.0
    rank = min(m, 1 + int(min(m, factorial2 / mean)))
    lower = (2 * rank * mean - factorial2) / (rank * (rank + 1))
    return _interval(max(mean / m, lower), min(1.0, mean - factorial2 / m))


def union_bounds(probabilities, factorial2):
    """Sharp (lower, upper) for P(N > 0), retaining every marginal."""
    probs = sorted(map(float, probabilities), reverse=True)
    if any(not 0 <= prob <= 1 for prob in probs):
        raise ValueError("invalid marginal probability")
    mean, factorial2 = fsum(probs), float(factorial2)
    lower, upper = moment_bounds(len(probs), mean, factorial2)
    if not probs:
        return lower, upper
    tail = correction = 0.0
    for rank in range(len(probs), 2, -1):
        prob = probs[rank - 1]
        correction += tail + (rank - 1) * prob
        tail += prob
        upper = min(upper, mean + (correction - factorial2) / (rank - 1))
    return _interval(max(lower, probs[0]), upper)


def no_hit_bounds(probabilities, factorial2):
    """Sharp (lower, upper) for P(N = 0), retaining every marginal."""
    lower, upper = union_bounds(probabilities, factorial2)
    return 1 - upper, 1 - lower
