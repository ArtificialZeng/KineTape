# Static recovery by leaf peeling

Assume known kinematics, exact calibrated efforts, independent linear springs with known zeros, and no other unknown loads. Index each moving link by its incoming joint. The fixed root's mass is invisible to joint efforts, so exclude it. At pose $p$, let $z_j$ be COM height and $s_i$ spring deflection in joint coordinates. Holding effort satisfies

$$
u_i^p=\sum_{j\in T_i} a_{ij}^p m_j+s_i^p K_i,
\qquad a_{ij}^p=g\,\partial_{q_i}z_j(q^p),
$$

where $T_i$ includes $i$ and its descendants.

Stack poses within each joint. Order joint rows and parameter pairs $(m_i,K_i)$ children first. The resulting matrix $A$ is block lower triangular. After subtracting known descendant contributions, solve each pair using its diagonal block $B_i=[a_{ii}\;\;s_i]$. Column rank two at every joint suffices.

For two poses the matrix is square, with

$$
\det A=\prod_i(a_{ii}^1s_i^2-a_{ii}^2s_i^1).
$$

Thus recovery fails exactly when some factor vanishes. A null direction preserves efforts and, for sufficiently small perturbations, strict positivity and strict stability with positive definite stiffness. No feasible pair works iff every pair has a vanishing factor, possibly at different joints.

### Three poses

Consider a vertical-plane revolute arm with a radial slider. In normalized units take $g=1$, $z_1=\sin\theta$, $z_2=(2+d)\sin\theta$, and zero spring offsets. Sample $\theta=0,\pi/6,\pi/2$ with $d=\sin\theta$. The slider measures only $d(m_2+K_2)$. Yet parent effort is

$$
(m_1+2m_2)\cos\theta+K_1\theta+m_2\sin\theta\cos\theta.
$$

The first and last poses isolate the first two coefficients. The middle pose then fixes $m_2$, hence $m_1$ and $K_2$. Ancestor measurements resolve the local ambiguity. Sufficiently stiff springs dominate the gravity Hessian at all three poses, ensuring static stability.
