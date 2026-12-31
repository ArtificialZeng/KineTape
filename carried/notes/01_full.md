# All-pad rotation: injective, but quadratically ill-conditioned

Use zero-based tile coordinates, $x_i^{(b)}=hD_{c_i b}$, and assume feasible static poses. For parameter differences put $g_i=-\delta a_i/2$, $u_{ij}=\delta w_{ij}$. At each retained port $b\ne c_i$ the normalized force difference is
\[
e_{ib}=\delta F_i^{(b)}/(2h)=g_i-\sum_{j:c_j=b}u_{ij}.
\]
Extend both parameters by zero to the infinite tile. This preserves residuals exactly, including at exterior vertices.

**Path reduction.** Group columns into $X_k=(4k-1,4k)$ and $Y_k=(4k+1,4k+2)$. Within each pair the horizontal edge is an isolated bicolor edge. Thus its endpoint gauges coincide up to residuals. Denote pair averages by

| row | X | Y |
|---|---|---|
| $2m-1$ | $P$ | $R$ |
| $2m$ | $Q$ | $S$ |

Reading the tile, every remaining bicolor path has three edges. Its middle edge joins these rows vertically. In X the upper endpoint's other neighbor lies horizontally outward, the lower one's directly below; in Y these are directly above and horizontally outward, respectively. Each leaf fixes its edge to its gauge. Equating the two estimates of the middle weight gives, suppressing $(m,k)$,
\[
P+P_{m+1,k}=Q+R_{m,j}\quad(j=k-1,k),
\qquad S+S_{m-1,k}=R+Q_{m,j}\quad(j=k,k+1).
\]
Each equality holds modulo errors of total $\ell^2$ norm $O(\|e\|_2)$ by bounded overlap.

Subtracting paired equations controls horizontal differences of $R,Q$. Summing from outside the crop costs $O(L)$ in norm. The equations then control vertical sums of consecutive $P,S$; alternating summation costs another $O(L)$. Leaf and middle reconstruction therefore gives $\|(g,u)\|_2\lesssim L^2\|e\|_2$, proving injectivity on every crop.

**Sharp example.** Take $f_t=\sin(\pi t/n)$ on $[0,n]$, zero elsewhere, $p_t=(-1)^t f_t$, with $n\asymp L$ and translate the pattern to leave an interior margin. Set
\[
P=f_kp_m,\quad Q=0,\quad S=f_kp_{m+1},\quad R=f_k(p_m+p_{m+1}).
\]
Assign both gauges and the isolated edge their pair value, leaf edges their leaf gauge, and middle edges the lower estimate. Only the first equation with $j=k-1$ incurs mismatch: $(f_k-f_{k-1})(p_m+p_{m+1})$. Its norm is $O(n^{-2})\|P\|_2$. Hence worst-case inverse gain is $\Theta(L^2)$ for normalized data. Small scaling around strictly positive parameters preserves admissibility; no exact ambiguity is implied.
