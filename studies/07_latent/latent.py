"""Exact broadcast-gate predictor, reset tomography and finite belief control."""
from collections import Counter, defaultdict
from functools import cache


def encode(mask):
    times = []
    while mask:
        times.append(max((mask & -mask).bit_length(), times[-1] + 2 if times else 1))
        mask &= mask - 1
    return tuple(times)


@cache
def step(fleet, green):
    after, count = [], 0
    for lane in fleet:
        served = int(bool(lane) and green and lane[0] == 1)
        count += served
        times = enumerate(lane[served:])
        after.append(tuple(max(time - 1, 2 * rank + 1) for rank, time in times))
    return tuple(sorted(after)), count


def last_hit(prefix, greens):
    rank = 0
    for tick in greens:
        if tick >= prefix[rank]:
            rank += 1
            if rank == len(prefix):
                return tick == greens[-1]
    return False


def recover(lanes, readings):
    prefixes = {}
    for probe in sorted(readings, key=lambda row: (len(row), row)):
        known = sum(num for row, num in prefixes.items() if last_hit(row, probe))
        prefixes[probe] = readings[probe] - known
    exact = Counter({(): lanes, **prefixes})
    for row, num in prefixes.items():
        exact[row[:-1]] -= num
    return exact


@cache
def plan(belief, horizon, adaptive=True):
    if not horizon:
        return 0, ()
    choices = []
    for green in (0, 1):
        groups, score = defaultdict(Counter), 0
        for fleet, weight in belief:
            after, count = step(fleet, green)
            score += weight * (int(count > 0) - 2 * max(0, count - 1))
            groups[count if adaptive else None][after] += weight
        children = {obs: plan(tuple(sorted(group.items())), horizon - 1, adaptive)
                    for obs, group in groups.items()}
        score += sum(child[0] for child in children.values())
        choices.append((score, (green, {obs: child[1] for obs, child in children.items()})))
    return max(choices, key=lambda option: option[0])
