# Refinement from one failed edge

`solve(n, d, cost, oracle)` takes positive dimensions and finite additive costs
`cost[i][a]` (or `cost(i,a)`). It returns a list of labels or `None`, paired
with the number of oracle calls. The oracle must not mutate its input.
There is a fixed unknown set F of forbidden triples `(i,a,b)`. The oracle
returns `None` exactly for feasible plans; otherwise it reports the zero-based
index of a selected forbidden edge. Temporal ordering and ties do not matter.

Start with an empty learned set S. For fixed first label a, the cheapest
suffix avoiding S has value

    V[n-1,a] = cost[n-1][a]
    V[i,a] = cost[i][a] + min { V[i+1,b] : (i,a,b) not in S }.

An empty minimum is unreachable. Every suffix splits into its first label
and a compatible shorter suffix, proving the recurrence by backward induction.
Sort reachable states by `(value,label)` and store the first compatible
successor. Following these choices from the cheapest initial state gives
the lexicographically first relaxed optimum. After failure at i, add only
`(i,plan[i],plan[i+1])`; layers strictly to its right remain valid.

Always S ⊆ F, so the relaxed minimum lower-bounds the true optimum.
An accepted plan attains that bound; an empty layer proves infeasibility.
Every failure adds a distinct triple because the queried plan avoids S.
Thus there are at most |F| ≤ (n−1)d² failures, plus one call on success.
No inference uses unreported edges. A full pass costs O(nd log(d+1) + |S|)
expected time: every skipped successor charges a distinct blocked triple.
Space is O(nd + |S|). Optimality assumes exact cost arithmetic; floating-point
rounding, noisy feedback or context-dependent failures can invalidate guarantees.

## Single synthetic run

Costs by row: `(2,0,5), (4,0,1), (2,0,5), (4,0,5)`.
F = `{(2,1,1), (1,1,0), (0,1,2)}` (3 of 27 triples; on edge 2 only
the middle pair fails). Reporting the lowest failed index yielded
`1111 → 2`, `1101 → 1`, `1201 → 0`, `1110 → None`: cost 4, four calls.
