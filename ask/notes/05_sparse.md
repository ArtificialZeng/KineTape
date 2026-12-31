# Minimum exact-query certificate for a fixed winner

Fix a feasible winner $T$, realized costs $c_i\in[L_i,U_i]$, and $\epsilon\ge0$. Assume a fixed feasible family, known pressures, independent closed intervals, and one unit-cost exact query per candidate. A certificate fixes queried costs at their realized values and guarantees $J(T)\le J(S)+\epsilon$ for every feasible $S$ on every remaining completion.

For each $i\in T$ and competitor $S$, skip the comparison if $i\in S$ and $p_{iT}\le p_{iS}+\epsilon$, since the shared candidate always witnesses the inequality. Otherwise it cannot witness it. Put $D=S\setminus\{i\}$.

For each row of the table set $a=q+p_{iT}-\epsilon$.

| Cost level $q$ | Escape set $E$ |
|---|---|
| $c_i$ | $\varnothing$ |
| $U_i$ | $\{i\}$ |

Discard the row if any $j\in D$ satisfies $L_j+p_{jS}\ge a$. Otherwise add the hyperedge

$$
E\cup\{j\in D:c_j+p_{jS}\ge a\}.
$$

Minimize $\sum_k z_k$ over binary query indicators subject to $\sum_{k\in A}z_k\ge1$ for every added edge $A$.

**Exactness.** A missed edge permits setting cost $i$ to $q$ and every unqueried member of $D$ to its lower bound simultaneously. Every competitor term then falls strictly below the required threshold. Conversely, use the realized row when $i$ is queried and the upper row otherwise. A discarded row or a queried witness covers even the largest possible cost of $i$. Thus hitting all edges is necessary and sufficient.

The optimum counts distinct queries across all comparisons. Its use as a benchmark requires the realized costs.
