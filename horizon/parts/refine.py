from operator import index


def solve(n, d, cost, oracle):
    """Minimize sum(cost[i][plan[i]]) using zero-based failed-edge feedback."""
    if n < 1 or d < 1:
        raise ValueError("n and d must be positive")
    if callable(cost):
        cost = [[cost(site, label) for label in range(d)] for site in range(n)]
    elif hasattr(cost, "tolist"):
        cost = cost.tolist()

    blocked = [[set() for _ in range(d)] for _ in range(n - 1)]
    successor = [[None] * d for _ in range(n - 1)]
    layers = [None] * n
    layers[-1] = sorted((cost[-1][label], label) for label in range(d))
    dirty = n - 2
    calls = 0

    while True:
        for edge in range(dirty, -1, -1):
            layer = []
            for left in range(d):
                for tail, right in layers[edge + 1]:
                    if right not in blocked[edge][left]:
                        layer.append((cost[edge][left] + tail, left))
                        successor[edge][left] = right
                        break
            if not layer:
                return None, calls
            layers[edge] = sorted(layer)

        plan = [layers[0][0][1]]
        for choices in successor:
            plan.append(choices[plan[-1]])
        failed = oracle(plan)
        calls += 1
        if failed is None:
            return plan, calls
        dirty = index(failed)
        if not 0 <= dirty < n - 1:
            raise ValueError("oracle returned an invalid edge index")
        blocked[dirty][plan[dirty]].add(plan[dirty + 1])
