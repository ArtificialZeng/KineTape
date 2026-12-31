# Independent delay intervals

Assume the supplied pre-contact edge criterion is exact. Each car receives a nonempty inclusive integer interval in `[0,D-1]`; zero is optional. Every combination must be safe. No monotonicity of the tables is required.

Let `I ~ᵢ J` mean that every entry of `H[i,I,J]` on the rectangle `I × J` is negative. A box is safe exactly when all consecutive intervals are compatible: a bad pair can be extended by arbitrary choices elsewhere, and compatible edges certify every tuple.

For each of the `M = D(D+1)/2` intervals, store the maximum safe prefix volume ending there:

```
F[0,J]   = |J|
F[i+1,J] = |J| max { F[i,I] : I ~ᵢ J }      (empty maximum = 0)
```

Only the last interval constrains an extension, and adding `J` multiplies the prefix volume by its width. Induction gives optimality; backtrack maximizing predecessors from the largest final score. Products use Python integers. No feasible tuple returns `(0, [])`.

At each edge, assign reachable predecessors bit positions in ascending score order. Sweeping front delays, toggle each interval at its start and just past its end. For every unsafe pair, remove all covering predecessors from the rear delay's mask. Intersect these masks incrementally as each rear interval grows; the highest surviving bit gives an optimal predecessor. Per edge this takes `O(M log M)` score comparisons and `O(M + D²)` operations on masks of at most `M` bits, plus `O(M)` score multiplications. Store `O(nM)` parent indices.

## Cost of independent choice

Consider `m` disjoint pairs with unrestricted edges between pairs. Within each pair require `rear ≤ front`. Coordinated choices admit `D(D+1)/2` tuples per pair. If the minimum front delay is `t`, the largest rectangle is `[t,D-1] × [0,t]`, of size `(D-t)(t+1)`, maximized at `floor((D+1)²/4)`. Thus for 64 cars and 25 delays the best box retains exactly `(169/325)^32 = (13/25)^32` of all safe tuples. Even arbitrary independent subsets cannot improve this example. The gap measures choice count, not collision probability; this is a synthetic relation, not a physical-data result.
