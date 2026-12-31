from functools import cache
from itertools import combinations


def collisions(mask):
    return sum(1 << index for index, (left, right) in enumerate(combinations(range(65), 2))
               if not ((mask >> left) ^ (mask >> right)) & 1)


def earliest_fixed(options, deadline):
    full = (1 << 2080) - 1
    forced = [full]
    slots = [[] for slot in range(1 + deadline)]
    for mask, query in options:
        if query[1] <= deadline:
            slots[query[1]].append((collisions(mask), query))
    for group in slots[1:]:
        forced.append(forced[-1])
        for same, _ in group:
            forced[-1] &= same

    @cache
    def solve(slot, pairs):
        if not pairs:
            return ()
        if pairs & forced[slot]:
            return None
        best = None
        for same, query in slots[slot]:
            prefix = solve(slot - 1, pairs & same)
            if prefix is not None:
                best = prefix + (query,)
                break
        return best
    answer = solve(deadline, full)
    return answer, solve.cache_info().currsize
