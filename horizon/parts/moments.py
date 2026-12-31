from fractions import Fraction


def pair_bounds(sites, active, both):
    """Return (minimum, maximum) no-hit witnesses as count -> Fraction maps.

    active and both are the one-site and distinct-pair all-active probabilities.
    """
    if not isinstance(sites, int) or sites < 2:
        raise ValueError("at least two sites required")
    if not all(isinstance(value, (int, Fraction, str)) for value in (active, both)):
        raise TypeError("use integers, Fractions or rational strings")
    mean = sites * Fraction(active)
    pair = Fraction(both)
    second = sites * (sites - 1) * pair
    base = mean // 1
    least = base * (2 * mean - base - 1)
    if not (0 <= mean <= sites and least <= second <= (sites - 1) * mean):
        raise ValueError("infeasible exchangeable pair law")
    if not mean:
        return {0: Fraction(1)}, {0: Fraction(1)}

    pivot = min(sites - 1, 1 + second // mean)
    left = mean - second / pivot
    right = (second - (pivot - 1) * mean) / (pivot + 1)
    maximum = {0: 1 - left - right, pivot: left, pivot + 1: right}

    mass_zero = 1 - mean + second / sites
    if mass_zero >= 0:
        minimum = {0: mass_zero, 1: mean - sites * pair, sites: pair}
    else:
        mix = (second - least) / (sites * (mean - 1) - least)
        tail = (mean - 1) / (sites - 1)
        minimum = {0: Fraction(0), 1: mix * (1 - tail), sites: mix * tail}
        for count, weight in ((base, base + 1 - mean), (base + 1, mean - base)):
            minimum[count] = minimum.get(count, 0) + (1 - mix) * weight
    return minimum, maximum
