# Fixed-plate handoff under motor limits

Assume quasistatic vertical balance, zero-load touching allowed, and closed motor bounds. For gap $g\ge0$, let $x=h\mathbf1-g$. Upward contact loads $r\ge0$ satisfy

$$Ar=W(1,c_x,c_y)^T,\qquad \ell\le Kx+r\le u,\qquad g_i r_i=0,$$

where column $i$ of $A$ is $(1,p_{ix},p_{iy})^T$, $p_i$ is the site position, $W>0$ the weight and $c$ the projected COM. Thus positive loads span the COM; the motor supplies spring effort plus payload load.

**Exact test for arbitrary SPD $K$.** For each site subset $S$, form the polyhedron $P_S$ by replacing complementarity with $g_S=0$, $r_{S^c}=0$. Connect two nonempty cells iff their intersection is feasible (an LP): the union touches and only the intersection may carry. A continuous piecewise-affine handoff exists iff one graph component meets both prescribed gap slices. Include prescribed endpoint loads or carrier restrictions in those slices. Indeed, distinct components give disjoint relatively closed finite unions, which a continuous path cannot cross. Conversely, choose witnesses at endpoints and successive intersections; straight segments within each convex cell suffice. Disjoint endpoint carriers need not share load directly.

**Close–transfer–open.** For endpoint heights $x^0,x^1$, choose a common bridge $m\le h\mathbf1$ dominating both. Move to $m$ holding $r^0$, interpolate loads there, then move to $x^1$ holding $r^1$. This works iff both loads satisfy endpoint feasibility and their respective motor bounds at $m$: each loaded site stays closed and effort is affine per leg.

For the stated grounded grid and $\ell_i\le a_i h$ (including signed or nonnegative motors), endpoint feasibility alone suffices. Set $q=\max(x^0,x^1)$ componentwise. At $q$, each upper bound follows by comparison with the endpoint attaining $q_i$ (use the loaded endpoint when applicable), since off-diagonals are nonpositive. Lower bounds can fail. Choose instead

$$m=\arg\min_{q\le z\le h\mathbf1}\left(\tfrac12 z^TKz-\ell^Tz\right).$$

Coordinate optimality gives $(Km)_i\ge\ell_i$ below the ceiling; at the ceiling grounding guarantees it. Wherever $m_i>q_i$, optimality gives $(Km)_i\le\ell_i$ and neither endpoint loads that site. Else effort only decreases from $q$.

**Naive bridge failure.** On a $3\times3$ grid take unit grounds, edges, height and centered weight, with motor limits $\pm3.5$. Load N, S, NW, SE equally, then E, W, NE, SW equally; set unloaded heights zero. Endpoint efforts lie in $[-2,3.25]$, but at $q$ the center needs $-4$. Raising it to $0.8$ restores feasibility. These are fixed-$K$ tests, not guarantees for unidentified stiffness or dynamics.
