# Exact window witnesses

Assume a nonempty lane, positive alphabet size `D`, integer `k >= 2`, and the supplied adjacent-edge safety criterion (`H < 0`). Sites are zero-based. A singleton flip must break an incident edge. Conversely, spacing leaves both neighbors of every flipped site unchanged, so its witness edge stays unsafe under every subset containing it. This is a statement about the safety predicate, not post-contact motion. Every length-`k` window sees at most one selected site.

Assign each selected site to one witnessing edge. Scan edges front to rear. On a safe transition `(a,b)` at edge `i`, one may mark `i` using any unsafe entry in column `b`, or `i+1` using any unsafe entry in row `a`. Such an alternative automatically differs from the background. These tests require no structure of the relations. At most one endpoint can be marked per edge. Marks occur in nondecreasing site order, and the spacing test prevents duplicate marks.

For each ending delay retain the lexicographically largest `(count, -last_site)`, initially `(0,k)` (fictitious last site `-k`). On each transition take the earliest eligible endpoint at distance at least `k` from the last mark, or neither if unavailable. Store a predecessor and the new choice for reconstruction.

**Dominance.** After reaching site `j`, any future mark has index at least `j`, and every past mark is at most `j`. Prefixes ending with the same delay admit the same safe suffixes and future edge certificates. At equal count, an earlier last mark permits every continuation of a later one. A higher-count prefix can adopt any lower-count continuation by dropping at most its first future mark: the second, if present, is at least `j+k`. Thus no final count is lost. This also justifies preferring a mark over skipping and the earlier endpoint over the later one. Induction gives the exact optimum for heterogeneous edges.

Time `O(n D²)`; auxiliary space `O(n D + D²)` including backpointers. No safe background raises `ValueError`; a safe lane without witnesses returns an empty mapping.
