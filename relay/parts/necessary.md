# Three poses: a uniform conditioning obstruction

Let $A_P H=HP$, with Euclidean coordinates $(H_{ii},H_{ij}:ij\in E)$ (one copy per undirected edge), Frobenius output norm, and $\|p_i\|_2\le B$. For $L\ge16$ set
$$
k=\lfloor\sqrt{2L}\rfloor+1,\qquad m=\lfloor L/k\rfloor-1.
$$
For **every** real design,
$$
\sigma_{\min}(A_P)\le C_L:=\frac{8B}{m}\operatorname{arsinh}(2m)
=O(B\log L/\sqrt L).
$$
The trivial bound $B$ also holds. The same upper bounds hold for Frobenius input or Euclidean spring coordinates $(\Delta a,\Delta w)$: in the latter case multiply $C_L$ by $\sqrt{10}$ since $\|(H_{ii},H_{ij})\|^2\le10\|(\Delta a,\Delta w)\|^2$.

**Proof.** A diagonal column suffices if any $\|p_i\|\le B/m$. Otherwise place $k^2$ squares of side $m$ with one unused row/column between successive squares. In each, let $d_i$ be grid distance to its complement in the infinite lattice, zero outside. Put $\phi_i=\sinh(\alpha d_i)$, $\alpha=4\operatorname{arsinh}(2m)/m$. For each coordinate unit vector $u$ use $v_i=\phi_i(u\times p_i)$. The adjoint diagonal vanishes; edge entries are $(\phi_i-\phi_j)u\cdot(p_i\times p_j)$.

Write $S=\sum\phi_i^2\|p_i\|^2$, $M=\sum_{\rm square}\|p_i\|^2$. Summed over the three axes, squared input norms equal $2S$. Charge each nonconstant edge to its deeper endpoint $i$. Since $|\Delta\phi|\le\alpha\cosh(\alpha d_i)$ and degree is at most four, summed squared adjoint norms are at most $4B^2\alpha^2(S+M)$. At least $m^2/4$ sites have $d_i\ge m/4$, hence $S\ge B^2m^2\ge M$. Some nonzero test therefore has ratio at most $2B\alpha$. Tests from distinct squares have disjoint supports both before and after applying the adjoint. Their span has dimension $k^2>2L=3N-(N+|E|)$, so min–max proves the claim, including rank deficiency.

**Sharper average bound.** Set $b_i=\|p_i\|^2/B^2$, $\rho=\sum b_i/N>0$, $\eta=\sum_{ij\in E} b_i b_j/(2N)$. Then
$$\sigma_{\min}\le 4\pi B\sqrt{\eta/L}/\rho.$$
Indeed, take $h=\lceil\sqrt{2L/\rho}\rceil$ and all three axes with orthonormal Fourier modes of frequencies $\{0,\ldots,h-1\}^2$ as cutoffs. For $h\le L$ the test matrix has operator norm at most $B$ by orthonormality, squared Frobenius norm $2h^2\rho B^2$. Assuming full rank, projecting off the adjoint kernel loses at most $2LB^2$, leaving at least $h^2\rho B^2$. Adjoint images are unchanged; their total squared norm is at most $2h^2\eta B^4[2\pi(h-1)/L]^2$ by the edge formula. Take the ratio and square root (complexification preserves singular values). For $h>L$, $\rho<2/L$; minimum degree two gives $\min b_i\le 2\eta/\rho$, so use the smallest diagonal column.

Thus $O(B/\sqrt L)$ holds whenever $\eta=O(\rho^2)$ or $\rho<2/L$; the fully uniform logarithm remains unresolved.

**Adaptive consequence.** Run any deterministic bounded policy noiselessly at $a_i=w_e=1$. For its realized $P$ choose a unit coordinate witness $H$. Both $K_0\pm tH$ remain admissible for $0<t<1/\sqrt5$ by Cauchy–Schwarz on row sums. Noise $\mp tHP$ reproduces that transcript inductively, with total norm at most $tC_L$. Thus worst-case coordinate error is at least $t$ at that noise budget. This is adversarial instability, not noiseless nonidentifiability.
