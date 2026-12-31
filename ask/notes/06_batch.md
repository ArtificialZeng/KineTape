# The cost of ties under optimistic ordering

Assume disjoint plans of at most $k$ items, independent closed intervals (pressures included), and exact queries. At $\epsilon=0$, any minimizer suffices. Stop whenever one plan wins on every completion. Otherwise query a fresh item in a plan of minimum current lower peak. Break ties arbitrarily.

Let $v$ be the realized optimum, $t$ the number of plans whose **initial** lower peak equals $v$, and $Q$ a smallest set of realized answers certifying some winner $W$. Then

$$\#\text{queries}\le k\bigl(|Q|+\max\{1,t\}\bigr).$$

Indeed, $Q$ touches at most $|Q|$ plans. For any untouched rival $R$, its initial lower peak is at least the upper peak of $W$ given $Q$ because independence lets both extremes occur together. The latter peak is at least $v$. Since the current minimum lower peak never exceeds $v$, only the $t$ initially tied plans can be queried among untouched rivals. If $Q$ also leaves $W$ untouched, even these rivals cannot be queried. At their first selection, the initial upper peak of $W$ would already be at most the current minimum lower peak, forcing a stop. Only $W$ could then cost extra.

**No uniform deterministic ratio.** Give $m+1$ singleton plans identical intervals $[1,2]$. Answer $2$ until only one plan remains unqueried. Before then, either of two unqueried plans could uniquely win. Fix the last value at $1$. Determinism reproduces the same $m$ queries. That last answer alone certifies optimality, allowing equality. Two fixed contributions below $1$ per plan give the same example for triples.
