# One planar displacement leaves the tree ambiguous

Let $T_i^s\in SE(2)$ be marker-to-world poses at snapshots $s=0,1$. Include the prescribed base, or condition on a chosen root's observed motion. Assume one port per edge, nonzero encoder **changes** $\Delta q_p=q_p^1-q_p^0$, freely placed hinge axes normal to the plane, and independent unknown gains.

Generically, all angular increments, including the root's, are pairwise distinct modulo $2\pi$. Then every rooted tree compatible with the prescribed root motion and every port bijection fit both snapshots.

Choose any edge $u\to v$ and its assigned port $p$. In parent coordinates set
$$
A_s=(T_u^s)^{-1}T_v^s,\qquad A_1A_0^{-1}=(R_\theta,t).
$$
The angle $\theta$ is the child's angular increment minus the parent's. Since $\det(I-R_\theta)=4\sin^2(\theta/2)>0$, this displacement is a rotation about $c=(I-R_\theta)^{-1}t$. Write $H_c(\alpha)$ for rotation about that point. Choose
$$
g_p=\frac{\theta+2\pi k}{\Delta q_p},\quad k\in\mathbb Z,
\qquad A(q)=H_c\!\left(g_p(q-q_p^0)\right)A_0.
$$
This matches both relative poses and fixes the hinge at $A_0^{-1}c$ in child coordinates. Each edge can be constructed independently. Multiplying along root paths recovers every world pose.

**Limits.** Equal angular increments can yield a nonzero pure translation, impossible for a single finite hinge. Identity allows a full turn if travel permits. A stationary root must itself be stationary in the data. Spatial screw motion with axial translation, constrained geometry or gains, and further snapshots can exclude candidates. The construction fits poses and encoders only. It gives no guarantee of matching holding currents or stable equilibria.
