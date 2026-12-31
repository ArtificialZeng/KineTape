import numpy as np


def solve(H, r, J):
    """Return a minimum (changed count, L1) jitter-safe plan, or None."""
    edges, domain, width = H.shape
    desired = list(map(int, r))
    if domain < 1 or width != domain or len(desired) != edges + 1 or J < 0:
        raise ValueError("Expected H of shape (len(r)-1, D, D), D > 0 and J >= 0")

    radius = min(int(J), domain - 1)
    labels = np.arange(domain)
    lower = np.maximum(labels - radius, 0)
    upper = np.minimum(labels + radius + 1, domain)
    suffix = [
        (int(delay != desired[-1]), abs(delay - desired[-1])) for delay in range(domain)
    ]
    successors = [None] * edges

    for edge in reversed(range(edges)):
        prefix = np.zeros((domain + 1, domain + 1), dtype=np.int64)
        prefix[1:, 1:] = (H[edge] >= 0).cumsum(axis=0).cumsum(axis=1)
        unsafe = (
            prefix[upper[:, None], upper]
            - prefix[lower[:, None], upper]
            - prefix[upper[:, None], lower]
            + prefix[lower[:, None], lower]
        )
        allowed = (unsafe == 0).tolist()
        ranked = sorted(
            (cost, delay) for delay, cost in enumerate(suffix) if cost is not None
        )
        current = [None] * domain
        choice = [None] * domain
        target = desired[edge]
        for delay, row in enumerate(allowed):
            for (changes, distance), other in ranked:
                if row[other]:
                    current[delay] = (
                        changes + (delay != target),
                        distance + abs(delay - target),
                    )
                    choice[delay] = other
                    break
        if not any(cost is not None for cost in current):
            return None
        successors[edge] = choice
        suffix = current

    _, first = min(
        (cost, delay) for delay, cost in enumerate(suffix) if cost is not None
    )
    plan = [first]
    for choice in successors:
        plan.append(choice[plan[-1]])
    return plan
