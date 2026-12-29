"""Exact max-sum elimination for additive Boolean intervention rewards."""

from collections.abc import Iterable
from operator import index


def _bits(mask: int):
    while mask:
        bit = mask & -mask
        yield bit
        mask ^= bit


def _subsets(mask: int):
    """All subsets, including zero, in the original bit coordinates."""
    subset = mask
    while subset:
        yield subset
        subset = (subset - 1) & mask
    yield 0


def _choose(tables, max_width):
    # Each factor makes a clique. Prefer low fill among feasible buckets.
    neighbors = {}
    for scope in tables:
        for bit in _bits(scope):
            neighbors[bit] = neighbors.get(bit, 0) | (scope ^ bit)

    def priority(bit):
        adjacent = neighbors[bit]
        degree = adjacent.bit_count()
        # Count each missing edge twice.
        missing = sum((adjacent & ~neighbors[b]).bit_count() - 1
                      for b in _bits(adjacent))
        return missing, degree, bit

    feasible = [b for b, adj in neighbors.items() if adj.bit_count() < max_width]
    if not feasible:
        width = min(adj.bit_count() for adj in neighbors.values()) + 1
        raise ValueError(f"elimination requires width {width}, max_width={max_width}")
    bit = min(feasible, key=priority)
    return bit, neighbors[bit]


def optimize(
    k: int, terms: Iterable[tuple[int, int, int]], max_width: int = 18
) -> tuple[int, int, int]:
    """Return (maximizing mask, exact score, peak bucket width).

    Each (care, on, value) adds the signed integer value iff (mask & care)
    equals on. Mask bits 0 through k-1 are allowed. Ties prefer a zero bit
    at the current elimination step, so the mask is deterministic but need
    not be the smallest optimum. Unused variables are zero.

    Width includes the eliminated bit. Both input scopes and intermediate
    buckets must fit max_width. The greedy ordering may raise ValueError
    even if some other elimination order would fit. Complexity is exponential
    in the largest bucket width. No approximation or fixed-width sums are used.
    """
    k, max_width = index(k), index(max_width)
    if k < 0 or max_width < 0:
        raise ValueError("k and max_width must be nonnegative")

    # The key of each table entry is a subset of its scope. Absent entries
    # have score zero. Combine duplicate terms before constructing any bucket.
    tables: dict[int, dict[int, int]] = {}
    for care, on, value in terms:
        care, on, value = index(care), index(on), index(value)
        if care < 0 or care.bit_length() > k or on < 0 or on & ~care:
            raise ValueError("on must be a subset of care and both must fit in k bits")
        if care.bit_count() > max_width:
            raise ValueError(f"input width {care.bit_count()} exceeds max_width={max_width}")
        table = tables.setdefault(care, {})
        table[on] = table.get(on, 0) + value

    score = tables.pop(0, {}).get(0, 0)
    decisions = []
    peak = 0
    while tables:
        bit, rest = _choose(tables, max_width)
        peak = max(peak, 1 + rest.bit_count())
        scopes = [scope for scope in tables if scope & bit]
        bucket = [(scope, tables.pop(scope)) for scope in scopes]
        message = tables.setdefault(rest, {}) if rest else {}
        take = set()
        for assignment in _subsets(rest):
            low = high = 0
            for scope, table in bucket:
                key = assignment & scope
                low += table.get(key, 0)
                high += table.get(key | bit, 0)
            if high > low:
                take.add(assignment)
                low = high
            message[assignment] = message.get(assignment, 0) + low
        if not rest:
            score += message[0]
        decisions.append((bit, rest, take))

    # At each reverse step all conditioning variables already have values.
    mask = 0
    for bit, rest, take in reversed(decisions):
        if (mask & rest) in take:
            mask |= bit
    return mask, score, peak
