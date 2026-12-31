# Exact calibration via rigidity

Let \(G=(V,E)\) be any simple candidate graph. Every port has an unknown ground spring \(a_i>0\); candidate weights \(w_{ij}\ge0\) may vanish. Assume exact full reactions, known zero baseline, and no active stops.

**Theorem.** A generic set of \(q=d+1\) simultaneous poses identifies all admissible parameters uniquely iff \(G\) is generically **independent** in dimension \(d\): the usual rigidity matrix has full row rank. Rigidity (full rank modulo rigid motions) is not required. If generic independence fails, no choice of \(q\) poses guarantees identification.

**Proof.** In pose space, the reaction at vertex \(i\) is the equilibrium sum
\[
y_i=a_i p_i+\sum_j w_{ij}(p_i-p_j),
\]
with ground pinned at the origin. A zero row \(p_i\) hides \(a_i\). Otherwise apply the same invertible coordinate change to commands and reactions, choosing a first coordinate nonzero at every vertex. Write \(p_i=t_i(1,z_i)\), \(y_i=(b_i,c_i)\). Then
\[
t_i(c_i-b_i z_i)=\sum_j t_i t_j w_{ij}(z_i-z_j),\qquad
a_i=\frac{b_i-\sum_j w_{ij}(t_i-t_j)}{t_i}.
\]
The stacked first equation is \(R_d(G,z)^T s\), with \(s_{ij}=t_i t_j w_{ij}\). Thus for these very poses, independence is sufficient, and any nonzero self-stress gives an invisible perturbation by undoing the edge scaling and adjusting grounds via the second equation. Small perturbations preserve strict positivity at any interior parameter point. At a boundary point ambiguity requires a nonzero such perturbation nonnegative on absent edges. Generic rank is maximal by polynomial minors; every placement is realizable with \(t_i=1\) (one uniform pose). This proves both directions.

**Cylinder versus ordered peeling.** Take \(C_m\square P_h\), \(m\ge3,h\ge2\), with open ends. Direct peeling solves remaining incident weights at a vertex of residual degree at most \(d\) using generic independent directions, then subtracts their contributions. For \(d=2\) it cannot start: minimum degree is three.

Nevertheless **three poses are optimal**. For any subset of \(k\ge2\) vertices occupying \(r\) axial columns and partially filling \(u\) nonempty rings, axial edges number at most \(k-r\), circumferential edges at most \(k-u\). Always \(r+u\ge3\): if \(r<3\), every occupied ring is partial, and one column requires at least two rings. Hence Laman’s independence criterion applies. Two poses fail because a cycle is dependent in one dimension.

Adding one diagonal per quadrilateral gives \(m(3h-2)>2mh-3\) edges, ruling out three poses. Four suffice: cap each end with a new apex to obtain a triangulated sphere, generically rigid in 3D by Gluck’s theorem and independent by Euler’s edge count. Deleting the caps preserves independence. These are pose counts, not conditioning or computational guarantees.
