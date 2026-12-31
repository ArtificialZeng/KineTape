from math import comb

HORIZON = 8
SCALE = 1 << HORIZON
KERNEL = [[comb(tick, lag) << (HORIZON - tick) for lag in range(1, tick + 1)]
          for tick in range(1, HORIZON + 1)]


def witness(slow, slack):
    candidates = []
    for row in KERNEL:
        total = support = 0
        for lag in sorted(range(len(row)), key=row.__getitem__, reverse=True):
            if slow & (1 << lag):
                support |= 1 << lag
                total += row[lag]
                if total > slack:
                    candidates.append((support.bit_count(), -total, support))
                    break
    return min(candidates)[2]


def bound(support):
    return max(sum(weight for lag, weight in enumerate(row) if support >> lag & 1)
               for row in KERNEL)


def solve(job, rules, plan, rollout):
    history = []
    while True:
        mask = plan(job, rules)
        failures = rollout(job, mask)
        added = {witness(slow, slack) for slow, slack in failures}
        history.append((mask, len(failures), sorted(added)))
        if not failures:
            return history
        if not added.isdisjoint(rules):
            raise ValueError('Planner violated an existing cut')
        rules.update(added)
