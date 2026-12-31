# Learning a supporting surface while it carries a load

**A sharp four-pose, three-height law for grounded square grids**

Can each actuator take a turn supporting a payload and still reveal its own mechanics if its force measurement is unusable precisely during that turn? We give a constructive answer. The local inverse uses exactly as many scalar observations as there are physical unknowns. A second result shows that any stable four-pose solution must vary the released heights on a positive density of sites. Both statements concern a specific physical observation model.

## 1. Query model and the sharp count

On an open $L\times L$ grid with $N=L^2$, let

$$
(Kx)_i = a_i x_i + \sum_{j\sim i}w_{ij}(x_i-x_j),\qquad a_i>0,\qquad w_{ij}=w_{ji}\ge0.
$$

There are $D=3N-2L$ independent entries including the diagonal. The parameter class contains an open box of strictly positive grounds and edges. Measure heights in units of a fixed positive payload lift $h$. Each prescribed pose has $p_{it}\le1$. At height one discard that actuator's reading entirely, since an unknown contact reaction may enter. At every other site read $(Kp_t)_i$ plus noise. No aggregate wrench side channel is used. Every site must be a scheduled carrier at least once. The static payload must be supportable in each pose. Assume no motor limits for the theorem. Feedback, raw sampling rate and controller effort are separate costs.

**Theorem 1.** For sufficiently large open squares with the projected center of mass in the interior region specified below, four poses suffice with levels $0,1/2,1$. They admit a local decoder retaining exactly $D$ scalars whose noise amplification is bounded independently of $L$ in both maximum and Euclidean norms. Three poses cannot guarantee noiseless identification for $L>2$.

**Necessity.** With $q$ poses at least $N$ readings are erased, leaving at most $(q-1)N$. For $q=3$ this is below $D$. Fewer than $D$ linear readings leave an invisible direction at any interior point. Even for deterministic adaptive choices, perturb along the kernel of the realized transcript. Each answer and thus every later command stays fixed. The same argument excludes fewer than $D$ retained scalar readings.

### Construction

Color unit squares black if their top-left corner $(i,j)$ has even sum. Give each black square coordinates $r=(i+j)/2$, $s=(i-j)/2$ and one label in $\{0,1,2,3\}$,

$$
c(r,s)=2(r\bmod2)+\big((s+\lfloor r/2\rfloor)\bmod2\big).
$$

Work first on the infinite grid. Each vertex joins two diagonally touching black squares that are consecutive in $r$ or $s$. Its two zero slots are the two incident labels. It takes the values $1$ and $1/2$ in the remaining slots, in the following order.

- On an $r$ link from $(r,s)$ to $(r+1,s)$ put one in the companion slot of the first label, and one half in the companion slot of the second. Companions swap 0 with 1 and 2 with 3.
- On an $s$ link from $(r,s)$ to $(r,s+1)$ the two available slots are consecutive. Put one in the lower slot for even $s$ and the upper slot for odd $s$. The remaining slot gets one half.

Every site carries once. At a corner of a black square, use the zero reading slot named by the *other* incident black square. Both neighbors on the other square are zero in that slot. Both neighbors on the chosen square have nonzero heights. Hence that response contains only two off-diagonal terms of the chosen square. Every physical edge borders exactly one black square.

Order corners cyclically, beginning at top left, and let $g_k$ be the off-diagonal entry on edge $k$ to $k+1$ modulo four. The four equations are $Bg=b$ with

$$
B_{k,k-1}=p_{k-1,t_k},\qquad B_{k,k}=p_{k+1,t_k},
$$

and other entries zero. Here $t_k$ is the selected slot at corner $k$. The absolute determinant is $3/8$ for all squares. One can verify the two-neighbor property and this determinant by the 32 black origins of one $8\times8$ period. Translation by eight on either grid axis changes the diagonal coordinates by multiples of four, preserving every rule. The finite enumeration is a proof by exhaustion in this period. See the executable certificate in the source package.

**A closed-form determinant.** The selected slots at the four corners are the labels of the adjacent black squares in directions $-r,-s,+r,+s$. The two $s$ neighbors have the same label. The $r$ neighbors have different labels because exactly one of the two intervening steps changes the parity of $\lfloor r/2\rfloor$. The two $s$-link words place their ones in opposite positions. Consequently the matrix has the form

$$
B=\begin{pmatrix}
a&0&0&b\\
1/2&1&0&0\\
0&c&d&0\\
0&0&1&1/2
\end{pmatrix},\qquad
\begin{pmatrix}a&b\\c&d\end{pmatrix}
\ \in\
\left\{\begin{pmatrix}1&1/2\\1/2&1\end{pmatrix},
\begin{pmatrix}1/2&1\\1&1/2\end{pmatrix}\right\}.
$$

Its determinant is $(ad-bc)/2$. Both choices give absolute determinant $3/8$ and maximum inverse row sum $22/3$. For a physical spring the recovered off-diagonal entry is the negative of its stiffness. A missing spring is just a zero entry.

At a flat boundary a partly cropped black square with an internal edge has exactly that one edge and its two endpoints. Read the first endpoint in cyclic edge order and divide by the nonzero neighbor coefficient. A one-corner intersection contributes nothing. No equation outside the grid is required. Finally each site uses its one intermediate reading to recover

$$
K_{ii}=2\left[y_{it}-\sum_{j\sim i}K_{ij}p_{jt}\right],\qquad p_{it}=1/2 .
$$

This spends one scalar per edge and one per diagonal. For unit absolute reading error each edge error is at most $22/3$ by the maximum absolute row sum of the four-by-four inverse, or two on a cut edge. Diagonal errors are bounded by $2(1+4\cdot22/3)$. Row sums give grounds. Each scalar affects only a bounded neighborhood, so bounded absolute row and column sums imply a uniform Euclidean bound as well.

**Support feasibility.** Each $3\times3$ crop contains all four carrier labels, another finite period check. Take one appropriate carrier from each corner crop. Their convex hull contains $[2,L-3]^2$ in lattice units. Indeed, in every direction the point in the matching corner crop attains at least the support function of that inner square. A center strictly inside admits positive loads even on the other assigned pads by first giving them sufficiently small positive weights. The certificate assumes static vertical balance. In dynamics we score contacts separately.

### What a controller gains from this budget

A useful output is a set of force plans. Consider holding the plane at unit height with some motors turned off, subtracting the prescribed contact loads. With all motors active the compensation is the vector of grounds. Then turn off one residue class of $i+2j$ modulo five at a time. Omitted sites have no shared neighbors and are never adjacent. An omitted site $v$ drops by $z_v=a_v/K_{vv}$. Its active neighbor $u$ needs extra effort $R_{uv}=w_{uv}z_v$. The six force plans determine

$$
z_v=1-\frac{\sum_{u\sim v} R_{uv}}{a_v},\qquad
K_{vv}=a_v/z_v,\qquad w_{uv}=R_{uv}/z_v.
$$

With grounds bounded above and below away from zero and bounded links, this inverse is uniformly Lipschitz by bounded degree. Thus a controller stably answering even these six requests faces the same identification lower bound. This argument concerns the specified compensation vectors, not arbitrary successful behaviors.

## 2. Why two heights fail even with an arbitrary carrier order

**Theorem 2.** Give each site one carrier slot $c_i$ among four. Let the remaining three heights have mean $b_i$, with $g_i=1-b_i$ bounded above and bounded away from zero. Define $e_i$ by

$$
p_i=b_i\mathbf1+g_i\mathbf e_{c_i}+e_i,\qquad
E^2=N^{-1}\sum_i\|e_i\|^2 .
$$

Here $\mathbf e_c$ is a coordinate basis vector. For the linear map $A$ from independent symmetric entries to all $3N$ free readings,

$$
\sigma_{\min}(A)\ \le\ C\sqrt{L^{-1}+E^2}.
$$

Constants depend only on the gap bounds. Consequently a fixed rest height per pad is unstable, even if different pads use different rest heights. For bounded heights, changing the free height at only a vanishing fraction of sites also fails. The construction in Theorem 1 shows that three distinct global heights suffice. We first prove this for one carrier slot per site and a fixed ceiling. The extension below covers repeated carriers. Additional sensors and extra poses change the problem.

**Proof.** Use independent diagonal and undirected entries as input coordinates. If not injective the least singular value is zero. Otherwise the adjoint kernel has dimension $3N-D=2L$. Let $S$ be the real skew matrix for a directed four-cycle, with $S_{a,a+1}=1$, $S_{a,a-1}=-1$ modulo four and remaining entries zero. For a scalar field $f$, set

$$
(Tf)_i=g_i f_i S_{c_i,:}.
$$

The carrier entry vanishes, so these are valid output-space tests. Their squared norms are $2\sum_i g_i^2|f_i|^2$. In the absence of deviations, the adjoint diagonal is zero by the zero row sum of $S$. Its edge coefficient is $g_i g_j(f_i-f_j) S_{c_i,c_j}$. Deviations add the dot products of the test at one endpoint with the deviation at the other and a diagonal term at the same endpoint. Bounded degree and the triangle inequality imply

$$
\|A^*Tf\|^2\le C_1\left(\sum_{ij\in E_{\rm grid}} |f_i-f_j|^2+
 \|f\|_\infty^2\sum_i\|e_i\|^2\right).
$$

Use $m=4L$ orthonormal complex Fourier modes with both integer frequencies in $[0,\lceil2\sqrt L\rceil)$, taking any $m$ for sufficiently large $L$. They have magnitude $1/\sqrt N$ and grid difference energy $O(1/L)$ since the open edges are a subset of periodic edges. The squared image norms summed over this basis are at most $C_2 m(1/L+E^2)$. In their span at least $m-2L$ orthonormal directions can be chosen so that $Tf$ is orthogonal to the adjoint kernel. The summed image energy on that subspace cannot exceed the full sum by trace invariance. One such direction therefore gives the stated norm ratio, using the lower bound on $g_i$. Complexification preserves real singular values.

**Repeated carriers.** A full-rank four-pose design has room for at most $2L$ additional erased scalars. Mark sites with more than one carrier slot as exceptional. At each, retain one designated erasure and restore all other rows mathematically. Choose any fixed admissible $b_i$ there and put the remaining bounded differences into $e_i$. This adds at most $O(1/L)$ to the mean square. The preceding proof uses no centering of $e_i$. Deleting the restored rows can only decrease the least singular value. This extends the binary obstruction to every schedule in which each site serves at least once.

For deterministic adaptive binary probes run the policy at an interior model, take a unit near-null direction, perturb by a small fixed amount and cancel the reading increments with opposite additive noise. Commands and erased slots stay unchanged by induction. Bounded degree preserves physical admissibility for a sufficiently small amplitude. This proves a worst-case instability, independent of any decoder choice.

## 3. Loaded motion and corrections for tracking error

The physical study uses a signed variant with the same carrier schedule. Replace the $r$-link half-height by $-1$ and the even-$s$ half-height by $-1/2$. Then $|\det B|=5/4$ and $\|B^{-1}\|_\infty\le2.4$. We retain redundant boundary readings and use zero exterior equations for absent edges. The measurement decoder $B_0$ for the independent entries has maximum row sum at most $\beta=2(1+4\cdot2.4)=21.2$. A matrix with entries bounded by one on the grid has absolute row sum at most five. Thus when actual normalized positions are $P+D_x$, the iteration

$$
K^{(0)}=B_0Y,\qquad K^{(k+1)}=B_0(Y-K^{(k)}D_x)
$$

is a contraction in maximum independent-entry norm if $q=5\beta\|D_x\|_{\max}<1$. The limiting sensitivity to retained reading errors is bounded by $\beta/(1-q)$. Encoder error adds a separate model-dependent perturbation. This condition guarantees numerical inversion under the assumed model, not physical contact safety.

Each window uses a free pad with mass $m$ and viscous damping $d$. Under the discrete semi-implicit step with implicit joint damping, and absent contact on that row,

$$
(Kx_k)_i=u_{ik}-m_i(x_{i,k+1}-2x_{ik}+x_{i,k-1})/\Delta t^2
                    -d_i(x_{i,k+1}-x_{ik})/\Delta t .
$$

Average with common normalized sine-squared weights $w_k$ and zero endpoints outside the window. Shifting the differences onto $w$ gives the formula in trial.py, using positions and commanded effort. This produces one effective probe per window, even if the free pads move. The discarded channels can contain arbitrary reactions. All pad positions, including carriers, still enter neighboring equations. A missed contact on a retained row invalidates the identity. Four windows do not mean four raw sensor samples. The lower bound in Section 1 applies to the compressed static interface, not to unrestricted time histories.

## 4. Why a quiet pose can still lose support

At an instantaneous parameter change with independent symmetric bounds $|\Delta a_i|\le A$ and $|\Delta w_{ij}|\le W$ on a connected candidate grid, let $A,W>0$. The worst instantaneous elastic force change before the next control update is

$$
\sup_{\Delta K}\|\Delta Kx\|_\infty
=\max_i\left(A|x_i|+W\sum_{j\sim i}|x_i-x_j|\right).
$$

The upper bound is the triangle inequality. Choose increments aligning all terms in a maximizing row for equality. Any supported pose has a site at $h>0$, giving lower bound $Ah$. Equality forces every neighbor there to have height $h$, and induction gives the unique minimizer $x=h\mathbf1$. At that pose every edge change is also invisible. This ideal common-box calculation is distinct from the heterogeneous fractional changes in the simulated plants.

Minimizing this force change need not preserve contact. With many simultaneous supports the nominal force at each can be small. For a four-corner hold, take all other pads a distance $g$ below the plane. The two incident links at each corner yield the simpler bound $hA+2gW$. With bilinear corner loads the minimum initial corner force on our layouts is at least

$$
0.70\cdot9.81(1-18/140)^2/4>1.30\ {\rm N}.
$$

At $g=0.10$ mm the largest possible elastic change at a corner at ideal tracking is at most $0.012\cdot275\cdot0.37+2\cdot0.00010\cdot245\cdot0.80=1.2602$ N. This comparison motivates the geometry. It does not prove contact persistence under compliant transient dynamics.
