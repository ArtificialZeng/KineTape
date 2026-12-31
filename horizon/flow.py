"""Sharp identification from positioned window counts, using integer flows.

Arc labels retain the *original* measurement word under interventions. Merging
labels after transforming would throw away information on compatible couplings.
"""

from collections import Counter, defaultdict, deque
from fractions import Fraction
from operator import index


def layers(H, counts):
    """Expand the first window into a prefix tree, then use overlap states."""
    if not counts or not counts[0]:
        raise ValueError("empty observations")
    k = len(next(iter(counts[0])))
    if k < 2 or len(counts) + k - 1 != len(H) + 1:
        raise ValueError("width")
    prev = None
    for table in counts:
        left = Counter()
        right = Counter()
        for w, c in table.items():
            if (
                len(w) != k
                or index(c) <= 0
                or any(not 0 <= index(a) < H.shape[1] for a in w)
            ):
                raise ValueError("bad local entry")
            left[w[:-1]] += index(c)
            right[w[1:]] += index(c)
        if prev is not None and prev != left:
            raise ValueError("inconsistent overlaps")
        prev = right
    result = []
    for length in range(1, k):
        labels = Counter()
        for w, c in counts[0].items():
            labels[w[:length]] += index(c)
        result.append([(w[:-1], w, c) for w, c in labels.items()])
    for table in counts:
        result.append([(w[:-1], w[1:], index(c)) for w, c in table.items()])
    return result


def maxflow(arcs, source, target):
    """Integer augmenting paths. Here the graphs are small and sparse."""
    graph = defaultdict(Counter)
    for a, b, c in arcs:
        graph[a][b] += c
    total = 0
    while True:
        q = deque([source])
        parent = {source: None}
        while q and target not in parent:
            u = q.popleft()
            for v, c in graph[u].items():
                if c > 0 and v not in parent:
                    parent[v] = u
                    q.append(v)
        if target not in parent:
            return total
        v = target
        path = []
        while v != source:
            u = parent[v]
            path.append((u, v))
            v = u
        add = min(graph[a][b] for a, b in path)
        for a, b in path:
            graph[a][b] -= add
            graph[b][a] += add
        total += add


def bounds(H, counts, force=()):
    """Exact min/max hit probability over *all* laws consistent with counts."""
    stages = layers(H, counts)
    clean = []
    fail = []
    units = sum(c for _, _, c in stages[0])
    for i, arcs in enumerate(stages):
        for a, b, c in arcs:
            u, v = (i, a), (i + 1, b)
            if (
                i
                and H[i - 1, 0 if i - 1 in force else a[-1], 0 if i in force else b[-1]]
                >= 0
            ):
                fail.append((u, "hit", c))
            else:
                clean.append((u, v, c))
            if i + 1 == len(stages):
                clean.append((v, "end", c))
    good = maxflow(clean, (0, ()), "end")
    bad = maxflow(clean + fail, (0, ()), "hit")
    return Fraction(units - good, units), Fraction(bad, units)


def shield(H, counts, budget, *, max_width=9):
    """Choose at most budget forced immediate stops to minimize worst risk.

    Jointly optimize the failure cut and the override bits by a layered DP.
    A mask encodes the source side of the cut at the current layer.
    """
    stages = layers(H, counts)
    units = sum(c for _, _, c in stages[0])
    # key = previous override, cut mask, number used. Value = cut cost, policy.
    costs = {(False, 1, 0): (0, ())}
    left = {(): 0}
    for i, arcs in enumerate(stages):
        right = {s: j for j, s in enumerate(sorted({b for _, b, _ in arcs}))}
        if len(right) > max_width:
            raise ValueError("too many live contexts for explicit cut enumeration")
        nxt = {}
        # Given an active tail, pay if the head is outside the cut, or if
        # the emergency action routes this arc to the failure sink.
        for (prev, mask, used), (cost, picks) in costs.items():
            for act in range(min(1, budget - used) + 1):
                active = 0
                reward = [0] * len(right)
                for a, b, c in arcs:
                    if mask >> left[a] & 1:
                        active += c
                        if (
                            i == 0
                            or H[i - 1, 0 if prev else a[-1], 0 if act else b[-1]] < 0
                        ):
                            reward[right[b]] += c
                for m in range(1 << len(right)):
                    val = (
                        cost
                        + active
                        - sum(r for j, r in enumerate(reward) if m >> j & 1)
                    )
                    key = (act, m, used + act)
                    cand = val, picks + ((i,) if act else ())
                    if key not in nxt or cand < nxt[key]:
                        nxt[key] = cand
        costs = nxt
        left = right
    # No penalty for a clean path that reaches the final layer.
    best = [None] * (budget + 1)
    for cost, picks in costs.values():
        choice = (Fraction(cost, units), picks)
        if best[len(picks)] is None or choice < best[len(picks)]:
            best[len(picks)] = choice
    for b in range(1, budget + 1):
        if best[b] is None or best[b - 1][0] <= best[b][0]:
            best[b] = best[b - 1]
    return best


def dag_diameter(vertices, arcs, source, sink):
    """DAG in topological order. Each arc is (tail, head, forbidden).

    The maximum over pairs of source-sink path laws having equal arc marginals.
    """
    incoming = defaultdict(list)
    outgoing = defaultdict(list)
    for u, v, bad in arcs:
        incoming[v].append((u, bad))
        outgoing[u].append((v, bad))
    live = {source}
    for v in vertices:
        if any(not bad and u in live for u, bad in incoming[v]):
            live.add(v)
    if sink not in live:
        return 0, Fraction(0)
    backward = {sink}
    for u in reversed(vertices):
        if any(not bad and v in backward for v, bad in outgoing[u]):
            backward.add(u)
    live &= backward
    longest = {source: 0}
    for v in vertices:
        if v != source:
            longest[v] = max(
                (
                    longest[u] + int(u in live and (bad or v not in live))
                    for u, bad in incoming[v]
                    if u in longest
                ),
                default=-len(vertices),
            )
    m = longest[sink]
    return m, Fraction(m - 1, m) if m else Fraction(0)
