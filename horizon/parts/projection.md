# Robust timing projection

Assume `H` has shape `(n-1, D, D)` with `n, D >= 1`, `r` has one integer per vehicle, and `J` is a nonnegative integer. A nominal delay `a` can realize exactly the integers in `I(a) = [max(0,a-J), min(D-1,a+J)]` after clipping.

Keep an edge transition `(a,b)` iff `H[i]` is negative throughout `I(a) × I(b)`. Necessity follows because independence lets any unsafe pair extend to a fleet jitter vector. Sufficiency follows because every realized adjacent pair lies in its respective rectangle. A two-dimensional prefix sum of `H[i] >= 0` counts unsafe entries in each rectangle in constant time after preprocessing. No monotonicity is needed.

Let `C_i(a) = (1[a != r[i]], |a-r[i]|)`. Initialize the last vehicle's suffix cost to `C_last(a)`. Working backward, set `F_i(a) = C_i(a) + min_b F_{i+1}(b)` over retained transitions to feasible suffixes, using componentwise addition and lexicographic comparison. An empty minimum means infeasible. For fixed `a`, the suffix interacts with the prefix only through `a`, and adding a fixed cost preserves the ordering. Thus the recurrence is exact by induction. Store the minimizing successors and follow them from the cheapest first label. Ties favor smaller labels, yielding the lexicographically smallest optimal plan. An entirely infeasible layer implies `None`.

Time is `O(n D²)` and auxiliary space is `O(n D + D²)`. The objective concerns nominal delays only. The guarantee uses the supplied pre-contact pairwise safety criterion and independent bounded jitter; it does not model post-contact dynamics or optimize jitter bounds.
