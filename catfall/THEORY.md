# What the passive bearing tells us

[Experiment](README.md) · [Protocol](PROTOCOL.md) · [Integration](connection.py) · [Identification](identify.py) · [Steering](steer.py)

There are three different questions. Can the positions identify the body? Which internal movements can turn it without relying on precise cancellation at the cargo? Can the heading persist after all motors stop? We give exact statements for a model class and distinguish them from the noisy decision procedure.

## 1. Two position histories determine one body

Assume one unpowered vertical pivot at unwrapped angle $\phi$ and one tree of parallel-plane slide translations. There is one unknown common slide ancestor. The $n\ge2$ labeled motors each contribute a nonzero complex vector $v_i$ per unit of actual encoder displacement $q_i$. Every link carries positive mass. A stationary payload is welded to one moving leaf once. No external axial moment acts except a possible constant viscous bearing coefficient $d\ge0$. At the start the system is at rest at $\phi=0$. The motor law can be unknown. It acts only on the internal coordinates.

Write $P_{bi}=1$ if slide $i$ carries link $b$, including itself, and zero otherwise. The home position of a link COM in the rotating frame is $p_b$. Its instantaneous position is $p_b+\sum_i P_{bi}v_i q_i$. Write $M_{ij}=\sum_b m_b P_{bi}P_{bj}$. Within one load state define

$$
L_i=\sum_b m_b P_{bi}\bar p_b v_i,\qquad
Z_{ij}=M_{ij}\bar v_i v_j=H_{ij}+i S_{ij}.
$$

Let $C$ include all home moments of inertia about the pivot including central moments and the rotor. Since $H$ is symmetric and $S$ skew, summing each body's orbital and spin momentum gives

$$
I(q)=C+2\operatorname{Re}(L)^\top q+q^\top H q,\qquad
B(q)=\operatorname{Im}(L)+S^\top q,\qquad
J=I(q)\dot\phi+B(q)^\top\dot q.
$$

Internal actuation exerts zero generalized force along the bearing coordinate. Thus $\dot J=-d\dot\phi$. The new cargo starts with zero momentum. Inelastic capture preserves generalized momentum, even though velocities jump. The simulator applies $M_{\rm after}\dot x^+=M_{\rm before}\dot x^-$ to the full generalized state at the shared pose. The following identity holds on either side and through capture.

$$
J+d\phi=0.
$$

Multiply by $dt$ and integrate against arbitrary smooth window weights. This yields a linear regression in the **position path**, with columns for $\phi\,dt$, $d\phi$, $2q_i\,d\phi$, $dq_i$, the independent terms of $qq^\top d\phi$ and $q_i\,dq_j-q_j\,dq_i$. No accelerometer, motor torque or base-effort reading appears. When $d=0$ time parametrization drops out of the unweighted line integrals.

**Identifiability hypothesis.** Suppose the transition is located and, separately on each side, the exact integrated rows have full column rank after fixing the coefficient of $d\phi$ to one. This requires sufficiently varied paths. For example, zero observed yaw with no coupling will not suffice. Solving gives $(L_0,Z_0,d)/C_0$ and $(L_1,Z_1,d)/C_1$. This is a statement about exact integrals. Finite samples alone do not determine arbitrary motion between readings.

### The scale can be recovered even when every port carries the load

Write $A=Z_0/C_0$, $B=Z_1/C_1$, $\lambda=C_1/C_0$, and $a_i=v_i P_{ti}$ for the loaded leaf $t$. For payload mass $m_L$,

$$
\lambda B-A=\frac{m_L}{C_0}\bar a a^\top .
$$

Both matrices are positive definite. Indeed the path indicator matrix, reordered by ancestry, is triangular with unit diagonal. The free quadratic form is its Gram matrix with positive mass weights and invertible diagonal slide scalings. The increment has rank one and is positive semidefinite. Therefore

$$
\lambda=\max_{x\ne0}\frac{x^*Ax}{x^*Bx}.
$$

The upper bound follows by positivity, and every nonzero vector in the kernel of $a^\top$ attains it. Such vectors exist for $n\ge2$. This aligns the two normalizations without a known inertial standard, known empty branch or measured actuator law. In the noisy implementation the generalized eigenvalue can be unstable. We initialize by fitting the rank-one identity jointly with the change of $L$ and refine in the observation metric.

Set $D_i=(\lambda B-A)_{ii}$, $U=\lambda L_1/C_1-L_0/C_0$, and let $p\ne0$ be the cargo's home COM. On its support $D_i=m_L|v_i|^2/C_0$ and $U_i=m_L\bar p v_i/C_0$. Thus the difference above also equals $\bar U U^\top/k$ for $k=m_L |p|^2/C_0$. The [tree reconstruction](https://github.com/ArtificialZeng/KineTape/blob/main/spindle/THEORY.md) now applies directly.

* Positive $D_i$ give the carrying path. On it $D_i/A_{ii}=m_L/M_{ii}$ strictly increases from common trunk $r$ to docked tip.
* $v_r/p=D_r/\overline{U_r}$ and $v_i/v_r=A_{ii}/\overline{A_{ri}}$ recover even idle axes. The subtree mass in cargo units is $|A_{ri}|^2/(A_{ii} D_r)$.
* $A_{ij}\ne0$ means the ports are comparable. Orient by decreasing subtree mass, take the closest ancestor and subtract child subtree masses for individual masses.

Only relative units are determined. A common rotation, a common length rescaling with compatible central moments and a common mass and damping rescaling preserve the normalized law. With independent slide trees the orientation of a detached idle tree can be unobservable.

## 2. A structural condition for steering while holding a load

At capture $q_c$ the cargo radius in home units is $z_c=1+\sum_i P_{ti}(v_i/p)q_{c,i}$. For each leaf $b$ solve

$$
\sum_i P_{bi}(v_i/p)(q_{e,i}-q_{c,i})=s_b g z_c,
$$

where $s_t=1$ and every other sign is negative. This fixes all requested tip displacements. The solver uses redundant motor directions to reduce sensitivity to errors in the slide vectors. The target radius and the displacements depend on the same axes.

**Which motor combinations protect the cargo?** For a nominal position change $x$ let each slide transmit an independent multiplier $g_i$ from an open interval about one. The exact set of changes that preserve the loaded point in the rotating frame for every such vector of multipliers is

$$
\left\{x:\ \sum_i g_i P_{ti}v_i x_i=0\text{ for all }g_i\right\}
=\{x:\ x_i=0\text{ on the carrying path}\}.
$$

Hold every multiplier fixed except one and subtract two evaluations. Since its axis is nonzero, every carrying component must vanish. Sufficiency is immediate. The ordinary two-row Jacobian null space includes cancellations valid for one nominal calibration. This theorem concerns independent multiplicative errors on displacement. Dynamic couplings can move a slide even with its reference fixed. The simulated excursion test measures that additional effect.

**Reachability at zero drag.** On a slice of shape space with carrying coordinates fixed, the bearing obeys $d\phi=\alpha^\top dq$ with $\alpha=-B/I$. Its skew derivative is

$$
F_{ij}=\partial_i\alpha_j-\partial_j\alpha_i
=-\frac{2S_{ij}}{I}+\frac{(\partial_i I) B_j-(\partial_j I) B_i}{I^2}.
$$

On a connected open box of idle slide positions, arbitrary net heading changes from closed shape paths are possible **if and only if** the restriction of $F$ to idle coordinates is nonzero somewhere. If it vanishes throughout, the form is exact on the box and all closed integrals vanish. Otherwise a small oriented circle about a point of nonzero curvature gives a nonzero integral by Stokes' theorem. Changing its radius continuously from zero sweeps an interval of achievable angles. Reversal supplies the opposite sign. Concatenation generates any finite angle. Travel to that point and back cancels. This argument assumes realizable shape paths with no prescribed time or loop budget. The preservation statement above and this reachability statement do not imply exact open-loop steering with unknown tracking errors.

For a circle of small radius $r$ in orthonormal directions $a,b$ in scaled coordinates with basis $W$, the leading term is $\pi r^2 a^\top W^\top F W b$. A leading left and right singular vector pair of the skew matrix maximizes this term. The implementation scales each port by remaining travel. It compares a basis for idle ports with a basis for the entire scaled cargo Jacobian null space. Both optimize the same local quantity. The final radius uses numerical line integration and the next loop uses the measured heading. The code evaluates curvature at the chosen endpoint. It need not find a remote usable region.

## 3. A discontinuity at positive drag

Starting at rest and capturing a stationary object preserves $J+d\phi=0$. If all velocities vanish at a final equilibrium then $J=0$. Any $d>0$ forces $\phi=0$ there, including for arbitrarily small $d$. More generally, if positions remain bounded and velocities tend to zero, heading tends to the initial angle. A short window near a different target cannot demonstrate a persistent rest state. A moving incoming load, external yaw drive, static friction or a brake that can latch invalidate this obstruction. The claim concerns this precise damping law. Finite sensor precision precludes an infallible zero-versus-arbitrarily-small test.

## What the program approximates

The detector takes the largest fourth position difference and checks its contrast. Smooth changes in other motor dynamics or weak impacts can defeat it. Cubic interpolation, Simpson quadrature and overlapping Hann windows approximate path integrals. A rank-one fit proposes scale and a thresholded graph. A nonlinear least-squares fit enforces the same links, masses, payload and drag on both sides. An inverse Jacobian supplies a **local** sensitivity score. The controller also tests the same endpoint against the previous independently computed prefix fit. The records overlap. There is no claim of independent samples, calibrated confidence, perfect event detection or general safety. A threshold on estimated $d/C_0$ supplies the practical drag gate. Positive drag below its resolution can escape detection.

Related work includes [falling-cat geometry](https://people.ucsc.edu/~rmont/papers/cat.PDF), [local connections for motion planning](https://doi.org/10.1177/0278364910394392), [data-driven connection modeling](https://arxiv.org/abs/1801.08190), [space manipulator identification](https://www.sciencedirect.com/science/article/pii/S0921889022001993) and [morphology discovery from proprioception](https://portal.fis.tum.de/en/publications/machine-learning-driven-self-discovery-of-the-robot-body-morpholo/). The contribution tested here is the link between two normalized position laws, recovery of the carrying path, and a prediction about the effect of restricting steering to its complement. No first-in-field claim is made.
