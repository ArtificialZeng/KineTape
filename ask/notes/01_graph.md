# Hidden springs and motion cuts

With independent weights, varying one changes endpoint efforts by $\pm\delta w(x_i-x_j)$. Hence all weights stay hidden iff each unknown edge joins identical height histories. A common rise reveals base slopes.

To expose every edge simultaneously, each must cross early/late. When only early rows are read, its noiseless early-row residual isolates its weight iff that endpoint has degree one among unknowns. Thus star forests suffice and are necessary (centers late). Independent endpoint choice requires a matching. Advance early pads by a feasible gap, divide residuals by that gap, then let partners catch up.

## Open four-neighbor grid

Incoming endpoints induce $M$ dimers. Assume $m,n\ge2$.

Each unit square contains at most two endpoints. Two rows therefore contain at most $n$, except $n+1$ at odd width, forcing vertical dimers in every odd column. Orient this exceptional pair first within four rows. Row three has $k$ endpoints, all even-column, matched downward. Their mates exclude at least $k+1$ adjacent columns if $k>0$. Otherwise row four still cannot be full. Thus four rows contain at most $2n$ endpoints.

For even $m$, grouping fours then possibly two gives **$M\le\lceil mn/4\rceil$**. Attain it with vertical dimers in successive row pairs alternating odd/even columns, starting odd. All other sites hold. Transpose for even width.

For odd sides, one leftover row contributes at most $\lceil2n/3\rceil$ endpoints (no three consecutive). Leaving it empty proves asymptotic sharpness of $1/4$ as both dimensions grow. An exact finite construction maximizes occupancy over row masks retaining the last two, padding both ends with empty rows. Accept triples iff every occupied middle site has exactly one occupied neighbor. Backtrack. Halve occupancy for $M$.
