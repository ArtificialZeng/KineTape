# A sharp two-support decision limit

Assume known base terms, $h>0$, and additive errors bounded by $\eta$ per effort reading, with no averaging guarantee. Require worst-case regret at most $\epsilon$.

Take two feasible triangles sharing a base, each with a different incoming pair’s candidate as its peak throughout. For example, use base endpoints $(\pm a,0)$, alternative apices $(\pm u,v)$, and load center $(0,v/2)$, with $0<u<a$ and $v>0$. Both apices carry half the load in their respective triangles. Neither triangle containing both apices balances. Keep base costs low. Give the independent apex stiffness intervals widths $B_k$ and centers $m_k$ with equal central peaks.

Run the controller on noiseless central readings. For each apex pair $k=A,B$, let $D_k=\max_t|x_i(t)-x_j(t)|$ over actual readings before stopping. After synchronization to height $s$, monotonicity gives $D_k\le H-s$. Set

$$q_k=\min\{B_k/2,\eta/D_k\},$$

using infinity for the quotient at zero gap. The two bodies
$(m_A+q_A,m_B-q_B)$ and $(m_A-q_A,m_B+q_B)$
produce that same transcript. Each partner’s effort changes by at most $q_kD_k\le\eta$, cancelable by sensor error. Thus even adaptive motions and stopping coincide.

The winner reverses, with **regret $h(q_A+q_B)$** for the wrong choice. Below this threshold no choice is certified. Equality suffices because the widest-gap reading and prior restrict each stiffness to radius at most $q_k$, so choosing the smaller midpoint peak guarantees this bound.

Hence a common gap cap $D$ with nonbinding priors requires $D\ge 2h\eta/\epsilon$ for positive $\epsilon$. Repetition cannot replace displacement.
