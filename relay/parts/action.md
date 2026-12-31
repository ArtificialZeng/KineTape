# One-loss allocation with passive stops

Let signed external force be $f$ (upward positive). Equilibrium satisfies

$$Kx=f+u+r,\quad 0\le r\perp x-\ell\ge0.$$

Reactions are passive, unbounded, and cost no actuator effort. SPD makes equilibrium unique by strict convexity of the elastic energy minus applied work over $x\ge\ell$. Assume $N\ge2$, independently bounded healthy forces $u_i\in[L_i,U_i]$, and a failed drive exerting zero without changing stiffness or stops.

## Exact plane: a local obstruction

Require $t\ge\ell$ componentwise. Set $d=Kt-f$; for a level plane $t=h\mathbf1$, $d_i=a_i h-f_i$ regardless of missing edges. Since $r_i=d_i-u_i$, the admissible forces before applying drive limits are

$$D_i=\begin{cases}\{d_i\}&t_i>\ell_i,\\(-\infty,d_i]&t_i=\ell_i.\end{cases}$$

Every single loss is tolerable only if $0\in D_i$ for every tip: zero deficit off stops, nonnegative deficit on stops. **The plane must already be a passive equilibrium.** Changing neighboring forces cannot redistribute elastic force at fixed displacement. If all healthy intervals contain zero and budget is only an upper cap, this condition suffices: switch everything off.

## Exact allocation test

Require nonempty $H_i=D_i\cap[L_i,U_i]$ since each tip survives some outage. Let $[m_i,M_i]$ be the range of continuous effort $g_i(u_i)$ on $H_i$, with $g_i(0)=0$ (e.g. weighted absolute force). Require total effort in $[A,B]$.

**Closed loop** (loss identified, then reallocate). Given the local tests, feasibility for every single loss is equivalent to

$$\sum_i m_i-\min_i m_i\le B,\qquad \sum_i M_i-\max_i M_i\ge A.$$

Deleting tip $j$ leaves the sum of surviving effort intervals, itself an interval. Intersect with $[A,B]$, choose a total, then fill from minima up to maxima. Test nominal totals separately if required.

**Open loop** (one preset, failed component erased). Choose $e_i\in[m_i,M_i]$ with $A\le\sum_i e_i-e_j\le B$ for every $j$: a linear program. For a cap alone, preset minima match recourse exactly. For fixed total 3 and three stopped tips with feasible forces $[0,1],[0,2],[0,2]$ and unit force costs, every surviving pair can supply 3, but a preset requires each force to equal 1.5.

For uncertain $K,f$, intersect $D_i$ over scenarios before testing if only loss is observed; test separately per scenario if demand is also observed. These are static guarantees, not transient recovery or fault detection.
