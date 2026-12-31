# Static equilibrium with unilateral floors

Use the calibrated stiffness and a prescribed finite load vector. Only indices
in $B=\{i:\ell_i> -\infty\}$ have lower stops. Contacts are frictionless,
with no upper stops or change in stiffness.

For symmetric nonnegative edge weights and positive anchors,
$$
v^T K v=\sum_i a_i v_i^2+\sum_{\{i,j\}}w_{ij}(v_i-v_j)^2>0
\quad(v\ne0).
$$
Thus the energy $x^TKx/2-f^Tx$ is coercive and strictly convex on a
nonempty closed convex feasible set. Its unique minimizer is characterized
by the KKT conditions for $r=Kx-f$:
$$
x_i\ge\ell_i,\quad r_i\ge0,\quad (x_i-\ell_i)r_i=0\quad(i\in B),
\qquad r_i=0\quad(i\notin B).
$$
Indeed, feasible coordinate variations give these signs; conversely they
imply $r^T(y-x)\ge0$ for every feasible $y$, sufficient by convexity.

## Parallel release

Initially pin $A=B$. At each pass set $F=A^c$, keep $x_A=\ell_A$ and solve
$$K_{FF}x_F=f_F-K_{FA}\ell_A.$$
Release **all** $D=\{i\in A:r_i<0\}$ simultaneously. If empty, return.

Every principal block $H$ has nonnegative inverse: if $Hz=b\ge0$, write
$z=z^+-z^-$ with disjoint nonnegative parts. Nonpositive off-diagonals give
$$0\le(z^-)^Tb\le -(z^-)^THz^-,$$
so $z^-=0$. Now the first pass is feasible because initially free pads
have no floors. After releasing $D$, the change on $G=F\cup D$ satisfies
$$K_{GG}\Delta x_G=-r_G\ge0,\qquad \Delta x_{G^c}=0.$$
Hence displacements never decrease, feasibility persists, and no released
pad needs repinning. At termination free reactions vanish and pinned
reactions are nonnegative, proving KKT. Zero-force touching is allowed.

There are at most $|B|$ release rounds and $|B|+1$ passes, each with at
most one sparse linear solve. An empty free set costs no solve. Grid storage
is linear before factorization; fill and iteration count can grow with grid
size. This is not a constant-time consequence of parallel calibration.
The proof assumes exact arithmetic and an SPD M-matrix. Floating-point
reactions are returned unmodified; near-zero contact labels may be sensitive.
