# One-trace slope uncertainty

On a free row, let the recorded traces be
$$
X=x+e,\qquad Z_j=z_j+u_j,\qquad
F=d_i x-\sum_{j\sim i}w_{ij}z_j+n,
$$
where $x,z_j$ are actual heights. Assume fixed quasistatic coefficients, $d_i\le D_i$, $\sum_j w_{ij}\le W_i$, and simultaneous pointwise bounds $|e|\le\epsilon, |u_j|\le\eta_j, |n|\le\sigma$. Allow separate encoder errors. Statistical independence is unnecessary.

Choose a contrast $c$ with $c^T\mathbf1=0, c^TX=1$, e.g. the centered recorded heights divided by their squared norm. A constant recorded trace gives no slope. Set
$$
\hat d=c^TF,\quad E=|c|^T(\sigma+D_i\epsilon),\quad
q_j=c^T(Z_j-H\mathbf1),\quad r_j=|c|^T\eta_j.
$$
Let $[L,U]$ span zero and every $[q_j-r_j,q_j+r_j]$. Since $c^Tz_j$ lies in its corresponding interval, nonnegative weights give
$$
d_i-\hat d=\sum_jw_{ij}c^Tz_j+d_i c^Te-c^Tn
\in[W_iL-E,W_iU+E].
$$
Thus the corrected center is $\hat d+W_i(L+U)/2$, with radius $E+W_i(U-L)/2$. For an exact weight sum $W_i$, omit zero when forming the span. Constant holder offsets cancel. Measured drift does not. Intersect with known degree bounds, using a singleton for an exact degree. An empty intersection flags inconsistent assumptions or data.

## Comparing separated supports

Propagate degree intervals through each known score $hd_i+p_i$, with $h\ge0$. Write the candidate and rival peaks as $\max(C,A)$ and $\max(C,B)$, where $C$ maximizes identical score functions only. Changed pressures stay separate. Use $-\infty$ for empty maxima. Superscripts $-,+$ denote maxima of lower and upper endpoints.

The candidate is no worse exactly when $A\le\max(C,B)$, hence certify it by
$$
A^+\le\max(C^-,B^-).
$$
The shared upper bound drops out. Strict victory instead requires $\max(C,A)<B$, certified by $\max(C^+,A^+)<B^-$. A dominant common term can force a tie. Check every rival for optimality or, with strict wins, uniqueness. Failed tests are inconclusive.
