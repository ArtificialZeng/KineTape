# Static peak interval for a fixed support set

Fix the revealed query $(S,h,p)$, with $p=0$ off $S$. Let $b_i$ be the measured spring sums and $B$ the unsigned vertex–edge incidence matrix of the allowed bipartite grid. Assume consistent data with $d_i-b_i>0$ and no further spring constraints. The compatible weights are exactly
$$
W=\{w\ge0:Bw=b\}.
$$
Orient edges from black to white. These are transportation flows with black supplies and white demands. Every edge is bounded by both endpoint sums.

For each vertex set $c_i=h d_i\mathbf1_{i\in S}+p_i$. On an incident edge $e=ij$, set $q_{ie}=-h\mathbf1_{j\in S}$, and zero elsewhere. For each signed row $r=(i,s)$, $s\in\{-1,1\}$, put $C_r=sc_i$, $A_r=sq_i$. The peak is $F(w)=\max_r(C_r+A_rw)$, regardless of support adjacency.

**Upper endpoint.** Interchanging the two maxima gives
$$
U=\max_r\left(C_r+\max_{w\in W} A_rw\right).
$$
Each inner problem is a maximum-profit flow. Only the winning row needs to attain its optimum in the maximizing body.

**Lower endpoint.** Requiring all rows to share one flow gives
$$
L=\min_{w\in W,\ t\in\mathbb R}\{t:C+Aw\le t\mathbf1\}.
$$
Its dual is
$$
\max_{\lambda,u}\{C^T\lambda+b^Tu:
\lambda\ge0,\ \mathbf1^T\lambda=1,\ B^Tu\le A^T\lambda\},
$$
with unrestricted vertex potentials $u$. Indeed, every compatible flow satisfies
$F(w)\ge\lambda^T(C+Aw)\ge C^T\lambda+b^Tu$.
Thus a feasible flow and dual pair certify the minimum if $\lambda$ charges only peak-attaining rows and the potential inequality is tight on every positive-flow edge. LP strong duality guarantees such witnesses.

Both extrema exist by compactness. Interpolating between optimizing flows preserves the measurements, and continuity of $F$ realizes every value in $[L,U]$. This interval concerns terminal effort only, not transfer transients.
