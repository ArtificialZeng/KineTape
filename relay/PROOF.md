# One more pose for stable embodied control

*Research note · open grids with one scalar actuator and force sensor per site · [experiments](README.md) · [中文](../docs/relay.zh-CN.md)*

How many times must a machine reconfigure its entire unloaded surface to predict the forces needed for arbitrary future support patterns? In a grounded spring grid of fixed dimension $d$, the sharp large-grid counts are **$d+1$ for exact noiseless recovery** and **$d+2$ for uniformly stable recovery**. They hold even if the requested outputs are restricted to a small family of static compensation tasks. An alternative two-pose protocol diagnoses changes under a damage prior. We give the proof and its failure modes below.

## 1. Observation and error model

Take $V=\{0,\ldots,L-1\}^d$, $N=L^d$, and open nearest-neighbor edges $E$. For displacements $x$, the unloaded holding forces are

$$
(Kx)_i=a_i x_i+\sum_{j\sim i} w_{ij}(x_i-x_j),\qquad
0<a_0\le a_i\le a_1,\qquad 0\le w_{ij}=w_{ji}\le w_1 .
$$

The intervals have nonempty interiors. There are no unknown offsets, hidden joints or stops during probing. A pose imposes a full displacement field and returns **all** force components simultaneously. Divide readings by the common amplitude. Write the $q$ commands as columns of $P$, with site vectors $p_i$ satisfying $\|p_i\|_2\le B$ independently of $L$. The observation is $Y=KP+F$. This costs $qN$ scalar readings. There is no assertion that sensing hardware, computation, energy or calibration time is constant.

Use the Euclidean norm of independent diagonal and undirected off-diagonal entries, denoted by $|H|_*$, and the Frobenius norm of the observation error. For fixed $d$ this parameter norm is uniformly equivalent to the Frobenius norm and to the Euclidean norm of spring coefficients. **Stable** means error at most $C\|F\|_F$ uniformly in $L$ for sufficiently small errors with constants independent of $L$. Errors can be adversarial. The lower bounds cover deterministic adaptive commands. No statement about random average-case noise follows just from these bounds.

## 2. The exact and stable thresholds

**Theorem 1.** For $L>d$, noiseless identification requires and admits $d+1$ poses. Over the family of growing grids, uniform stability requires and admits $d+2$ poses. The construction uses only displacements in $\{-1,0,1\}$ in amplitude units.

### Upper bounds

The all-ones pose gives $a$. For each axis $j$, use a stripe field $s_i=(-1)^{i_j}$. The reading

$$
t_{i,j}=\big(s_i(Ks)_i-a_i\big)/2
$$

is the sum of the two incident weights on that axis, with missing boundary edges counted as zero. Walk each coordinate line from its low end. Subtract the incoming edge from $t$ to get the outgoing edge. This is exact but can accumulate alternating errors over a whole line.

Take one extra pose. Let $p$ be the smallest prime at least $2d+1$, and displace only sites satisfying

$$
\sum_{j=1}^d j\,i_j=0\pmod p .
$$

Consecutive markers along any axis are exactly $p$ sites apart. No unmarked vertex borders two markers because the $2d$ residues $\pm j$ are distinct and nonzero. Thus just before every marker the negative marker-pose reading is exactly the edge going into it. **Restart** the recurrence there. The initial and terminal partial periods need no exterior readings.

If $|F_{it}|\le\epsilon$, ground errors are at most $\epsilon$ and edge errors at most $(p+1)\epsilon$. Each recovered coefficient is a linear combination of a bounded number of readings. Each reading contributes to at most $O(dp)$ coefficients with bounded multipliers. Bounded absolute row and column sums of this linear inverse imply a size-independent spectral norm. Passing from weights to matrix entries preserves this property. See [lattice.py](lattice.py).

### Why every bounded design with one fewer pose becomes ill-conditioned

There are $D=N+|E|=(d+1)N-dL^{d-1}$ independent coordinates. If $q\le d$ and $L>d$, $qN<D$. A kernel direction preserves every response at an interior parameter point, including the chosen commands of a deterministic adaptive experiment.

Now take $q=d+1$. Consider $A_P:H\mapsto HP$ on the symmetric grid pattern with one coordinate per diagonal and edge. For every such design and sufficiently large $L$,

$$
\sigma_{\min}(A_P)\ \le\ \frac{8B}{m}\operatorname{arsinh}(2^{d/2}m)
=O_d(B\log L/L^{1/d}),
\quad
k=\left\lfloor(dL^{d-1})^{1/d}\right\rfloor+1,\quad
m=\lfloor L/k\rfloor-1 .
$$

If $A_P$ lacks full column rank we are done. Otherwise its adjoint has nullity $dL^{d-1}$. If any $\|p_i\|\le B/m$, use the corresponding diagonal coordinate. Assume all are larger. Place $k^d$ disjoint boxes of side $m$ separated by one vacant layer. In each box put $r_i$ equal to the grid distance to the complement in the infinite lattice, zero outside. Define

$$
\phi_i=\sinh(\alpha r_i),\qquad
\alpha=4\operatorname{arsinh}(2^{d/2}m)/m,\qquad
S=\sum_i\phi_i^2\|p_i\|^2,\quad M=\sum_{i\text{ in box}}\|p_i\|^2 .
$$

At least $(m/2)^d$ sites have distance at least $m/4$, so $S\ge B^2 m^d\ge M$. For each elementary skew matrix $T=e_a e_b^\top-e_b e_a^\top$ with $a<b$, form an output-space vector $v_i^T=\phi_i T p_i$ (the superscript indexes the test). Its adjoint image has zero diagonals and edge coordinates $(\phi_i-\phi_j)p_j^\top T p_i$. The elementary identities

$$
\sum_T\|T p_i\|^2=d\|p_i\|^2,\qquad
\sum_T (p_j^\top T p_i)^2=\|p_i\|^2\|p_j\|^2-(p_i^\top p_j)^2
$$

follow by expanding the coordinate pairs. Charge each varying edge to the deeper endpoint $i$. There $|\phi_i-\phi_j|\le\alpha\cosh(\alpha r_i)$, and at most $2d$ charges arrive. Thus

$$
\sum_T\|A_P^*v^T\|^2\le 2d B^2\alpha^2(S+M),
\qquad
\sum_T\|v^T\|^2=d S .
$$

One nonzero test per box has norm ratio at most $2B\alpha$. Supports are disjoint both before and after the adjoint, since no edge joins two boxes. Every combination obeys the same bound. Their span has dimension $k^d>dL^{d-1}$, so a nonzero combination is orthogonal to the adjoint kernel. This bounds the least nonzero singular value as claimed.

**Adaptivity.** Run a deterministic policy without noise at fixed interior parameters $K_0$ and take its realized $P$. Choose a unit right singular direction $H$. At $K_0\pm tH$, noise $\mp tHP$ exactly reproduces that transcript by induction. Fixed sufficiently small $t>0$ preserves the parameter intervals by bounded degree. At least one error is $\ge t$ while both noise norms go to zero. This proves the lower bound even for nonlinear reconstruction. The rate above is an upper bound on the smallest singular value, with no optimality claim for the rate.

### A shorter local inverse in two dimensions

The simulation uses four fully signed masks with this repeating tile of row labels for a Walsh matrix $W$ satisfying $WW^\top=4I$.

~~~text
0 1 2 3             + + + +
2 3 0 1             + - + -
3 1 2 0             + + - -
2 0 3 1             + - - +
~~~

The row of $YW^\top/4$ gives the sum of matrix entries to each color. The own-color entry is the diagonal. In the periodic $4\times4$ torus every two-color component is a path on two or four vertices, as certified by [the six finite traversals](data/certificate.json). The infinite grid covers this torus locally bijectively. Every lift of a tree is a disjoint union of copies, and cropping can only shorten paths. An end edge is read at its leaf. A middle edge is an interior sum minus the adjacent end edge. [The decoder](model.py) averages equally short formulas. Entrywise errors are bounded by $\epsilon$ for diagonals, $2\epsilon$ for edges and $9\epsilon$ for absolute row sums. Clipping positive off-diagonals to zero does not increase these errors. Bounded reuse also gives Frobenius stability. No fitted parameter appears.

## 3. Why this bound also limits a controller

**Theorem 2.** For normalized static support compensation over arbitrary active sets, the same two thresholds hold. The lower bound already holds for $2d+2$ specified support requests, six on a square grid.

Consider a horizontal rigid payload at a prescribed lift $h>0$. Driven pads $A$ touch it. A specified nonnegative contact load $\lambda$ supported in $A$ has the required force and moments. Other motors $U=V\setminus A$ are off. Then

$$
x_A=h\mathbf1,\qquad x_U=-K_{UU}^{-1} K_{UA} h\mathbf1,\qquad
u=Kx+\lambda .
$$

These are the unique positions and commands for that support and load. The passive equations are weighted neighbor averages with a strictly positive ground weight, so $0\le x_U<h$. The task output is $f_A=(u-\lambda)/h$ on all sites, including zeros at inactive motors. It can equally be defined by unloaded holding forces. For the loaded interpretation choose a balanced known load on each requested set, e.g. a central mass on sufficiently large square arrays. No load prediction is needed.

For any two admissible matrices define $\Delta K=K'-K$. The fixed-target difference satisfies $\Delta x_U=-(K'_{UU})^{-1}(\Delta K x)_U$. By grounding $\|(K'_{UU})^{-1}\|_2\le 1/a_0$ and $\|K'\|_2\le a_1+4dw_1$. By row sparsity $\|\Delta K x\|_2\le h\sqrt{2d+1}\|\Delta K\|_F$. Thus all these tasks have a common stability constant per request. Recovered parameters can be clipped individually to their boxes before use.

Conversely, request the full support first. It returns $a$. Partition sites by the residue $\sum_j j\,i_j$ modulo $2d+1$. For each residue omit precisely that class. No two omitted pads are adjacent or share an active neighbor. Each omitted $j$ falls by a fraction $z_j=a_j/K_{jj}$ of the lift. The change at an active neighbor $i$ is therefore $R_{ij}=w_{ij}z_j$. Every directed edge is measured once. Since $\sum_{i\sim j}R_{ij}=a_j(1-z_j)$,

$$
z_j=1-\sum_{i\sim j} R_{ij}/a_j,\qquad
K_{jj}=a_j/z_j,\qquad w_{ij}=R_{ij}/z_j .
$$

All denominators are bounded away from zero on the stated boxes. Bounded reuse and clipping denominators to known lower bounds give a uniformly Lipschitz inverse for the stacked outputs. A controller stably answering even these requests would stably recover $K$, proving necessity. [Six-task example](lattice.py) · [roundoff](data/certificate.json).

This conclusion concerns the requested force vectors. It does not imply that every policy succeeding on a finite collection of lifts must identify the plant.

### A sharp static handoff rule

At fixed height let $g_i=h-x_i\ge0$ and $\lambda_i\ge0$ with $g_i\lambda_i=0$ and a positive total payload weight. Assume disjoint initial and final tight sets with strict gaps elsewhere. Count affine segments in joint position and pressure space, permitting motor commands on the union without limits.

On one segment a pad with positive load at either end must have zero gap throughout, by affinity and complementarity. With two segments any positive load at the bend therefore requires membership in both tight sets. This contradicts the positive total. One segment also fails, by subdivision. Three suffice. First bring the incoming pads into contact with the old load unchanged, using the union extension. Next interpolate the balanced pressures while all those pads touch. Finally retract the outgoing pads. Affinity preserves force balance and zero motor effort outside the union. Thus **three is minimal** for this static path class. This does not bound continuous nonlinear paths, dynamic speed or robustness. The dynamic experiment adds inertial and viscous compensation.

## 4. Two poses after damage

Start with a known old model. Grounds may change arbitrarily within the physical class. Edges can only weaken, by amounts $\ell_e\ge0$. A matching means no two positive losses share an endpoint.

**One pose cannot suffice** for arbitrary unknown ground drift and even one edge change. A zero command coordinate hides that ground. Otherwise a sufficiently small edge change can be concealed at both endpoints by adjusting their grounds to cancel its observed force, starting at an interior point.

### Two stripes, used in the simulator

Multiply each row of the column-parity and row-parity readings by the corresponding command sign. The two results are the ground plus twice the horizontal and vertical incident stiffness sums, respectively. Their mean is the new diagonal. Subtract the old predictions and take half the difference. The resulting clue is vertical loss minus horizontal loss, regardless of ground drift. For a matching its sign identifies the line direction and magnitude gives the loss. Pair marked endpoints in order on each line. The first marked endpoint has only one possible partner, so induction proves uniqueness.

For an old four-mask estimate and new readings both at precision $\epsilon$, each clue error is at most $8\epsilon+\epsilon$. The old diagonal cancels and there are at most four old edge errors of $2\epsilon$ each. Threshold at $9\epsilon$ to resolve all matching losses greater than $18\epsilon$. The code adds a numerical guard of $10^{-9}$. Averaging endpoints and adding the old estimate gives edge error at most $11\epsilon$. The new diagonal error is at most $\epsilon$. Require physical row sums after updating.

**Blind square.** Weaken all four edges on a square by $\ell$ and increase its grounds by $2\ell$. Diagonal changes vanish. Both stripe responses remain exactly unchanged, although a uniform pose sees $2\ell$ at each corner. A successful matching fit cannot by itself certify the damage assumption for stripes.

### Two diagonal phases can certify the assumption with exact data

**Theorem 3.** On an open square grid the two columns obtained by rotating $(1,1)$ by a quarter turn per unit increase of $i_1+i_2$ identify all matching losses. Moreover, no different nonnegative loss pattern, even one with shared endpoints, can mimic a matching in these exact readings. This statement assumes an exact old model.

Orient edges toward increasing level $r=i_1+i_2$. Write $J$ for a counterclockwise quarter turn and $p_i=J^r(1,1)^\top$. Neighbors have perpendicular codes. The dot product of the new response with $p_i/2$ gives the new diagonal. Project the change onto $Jp_i/2$ to get

$$
b_i=\sum_{i\to j}\ell_{ij}-\sum_{j\to i}\ell_{ji}.
$$

A matching produces positive tails and negative heads. Between levels $r$ and $r+1$ the induced graph is a path, interleaving heads and tails by first coordinate. Restrict to the marked endpoints assigned to that level pair and match consecutively, rejecting missing edges, unequal endpoint magnitudes or impossible stiffnesses. This is [phase.py](phase.py).

Suppose another nonnegative pattern gives the same divergence. Subtract the matching. Orient positive differences forward and negative differences backward. A nonzero difference gives a nonzero nonnegative circulation and hence a directed cycle. Backward edges belong to the matching, so no two occur consecutively on a simple cycle. A closed walk has equal numbers of forward and backward steps. They must alternate, trapping the cycle between just two consecutive levels. That graph is a path. Contradiction. Diagonals then fix all grounds. This also explains why rejection is informative even though **general** losses need not be uniquely identified.

**Noise boundary.** For a promised matching and losses above $18\epsilon$ the same sign, pairing and error bounds apply as for stripes. Certification against every out-of-class pattern uses exact data. Even inside the matching class there is no uniform entrywise inverse for these masks without a minimum loss scale. Along the middle two levels take the path on $2L-1$ vertices. Assign its alternating edges to two different matchings, with loss on edge $k$ equal to $\min(k,2L-1-k)/(L-1)$ for $1\le k\le2L-2$. Keep diagonals identical via ground changes. The maximum weight difference is one, while the largest measurement difference is $1/(L-1)$ by adjacent cancellation. [Executable witness and 3×3 census](phase_witness.py) · [output](data/phase.json). The census fixes diagonals and uses binary unit losses. Only the stripe method was used in the 24 damaged dynamic simulations.

## 5. Position relative to existing methods

[Coloring for sparse Hessian recovery](https://www.cs.purdue.edu/homes/apothen/Papers/hessian-coloring-joc.pdf) covers graph-based compression and substitution. [Matrix probing and its conditioning](https://epubs.siam.org/doi/10.1137/110825972) treats operator estimation from products. [Fixed-sparsity matrix approximation](https://epubs.siam.org/doi/10.1137/25M1742710) studies related query complexity under another approximation objective. The residue classes for task omissions use the geometry of [radius-one Lee codes](https://arxiv.org/abs/1706.03589). None of those ingredients is claimed as a new general technique. The claims to examine here are the precise bounded-probe threshold for this physical family, its equivalence to a finite set of support tasks and the two-phase damage certificate. These are author derivations, pending external review and a fuller priority search.
