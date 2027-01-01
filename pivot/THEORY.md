# What an unfamiliar body cannot learn in free flight

[Study](README.md) · [Protocol](PROTOCOL.md) · [Physical examples](example) · [中文](../docs/pivot.zh-CN.md)

## 1. Question and scope

Can arbitrarily clever motor excitation reveal the displacement of an unseen object carried at the tip of an unknown spatial chain? In the model below, **no single causal controller can guarantee the same nonzero displacement to arbitrary accuracy across all admissible bodies**. The obstruction survives motor dynamics, full attitude history and observations of the base position itself. It is possible to change this information boundary by changing the support.

The body is a tree of rigid links with ideal revolutes, free in zero gravity. A known port drives each measured hinge coordinate. The first motion starts at rest. An unseen cargo is attached at rest at an unknown fixture, then carried without external impulses. Its center is either fixed on the last link or translates along one hidden line in that frame. There is no external sensing of the links, payload, fixture, mass, internal deformations or support forces. A common actuator law may use joint coordinates, velocities, drive states and the commands. The theorem allows observed joint torques. An external calibrated thruster, known link dimensions, force transmission sensing, or an unscaled known payload could distinguish the examples. The intervention and finite precision experiments are separate from the ideal claim.

The [Weave result](../weave/THEORY.md) allowed a lever arm to float in a translational observation equation. That leaves open whether full dynamics would give the answer. Here we construct two realizable mechanisms with identical reduced dynamics.

## 2. A spatial family with equal input-output maps

First use a **chain** with bodies $0,\ldots,n$ starting at the base. Express vectors in common home axes. $Q_i$ rotates home vectors on link $i$ into world coordinates. Let $d$ be the world position of the base sensor. Use the sensor as the base origin and an incoming hinge point as the origin of each other link. Write $v_i$ for the vector to the next origin, $v_n$ for the terminal vector to the nominal load center, $z_i$ for a link's own center and $E_i=\int rr^\top\,dm$ for its central second moment. The physical inertia is $\operatorname{tr}(E_i)I-E_i$. Each link center has position

$$
x_k=d+\sum_i Q_i u_{ik},\qquad
u_{ik}=\begin{cases}v_i&i<k\\ z_i&i=k\\0&i>k.\end{cases}
$$

Let $M$ be total empty mass, $f_i>0$ its link fractions, $F_i=\sum_{k>i}f_k$, $\ell_i=f_i z_i+F_i v_i$ and $D=\sum_i Q_i\ell_i$. The empty center is $d+D$. With zero total linear momentum, eliminating translation gives kinetic energy

$$
T_e=\tfrac12\sum_{ij}\operatorname{tr}(\dot Q_i K_{ij}\dot Q_j^\top),\qquad
K_{ij}=\delta_{ij}E_i+M\sum_k f_k(u_{ik}-\ell_i)(u_{jk}-\ell_j)^\top .
$$

For $i<j$, every nonzero $u_{jk}$ is paired with $u_{ik}=v_i$. Hence

$$
K_{ij}=M(v_i-\ell_i)\ell_j^\top,\qquad
K_{ii}=E_i+M V_i,\qquad
V_i=f_i z_i z_i^\top+F_i v_i v_i^\top-\ell_i\ell_i^\top .
$$

Keep joint axes, fractions and drive properties. For $\lambda>1$, set

$$
M'=M/\lambda,\quad
v_i'=\ell_i+\lambda(v_i-\ell_i),\quad
z_i'=(\ell_i-F_i v_i')/f_i,\quad
E_i'=E_i+M V_i-M' V_i'.
$$

The vectors $\ell_i$ and **every** block $K_{ij}$ agree. For any strictly positive $E_i$ there is a neighborhood of 1 in which both moments are positive definite. At a prescribed scale define $C_i=M V_i-M'V_i'$ and take $E_i=\epsilon I+(-C_i)_+$ using the positive spectral part. Both moments are then strictly positive definite. An ellipsoid of suitable semiaxes and orientation realizes each central moment at the chosen mass. The bodies may have large extents or overlap. The model omits collision geometry. [The generator](twins.py) uses $\epsilon=0.007$ in SI units and $\lambda=1.24$.

### One terminal pickup

Write $\theta=m/(M+m)$ and let $B$ be the load center relative to the empty center. For unit direction $u$ fixed on the tip and slide coordinate $s$,

$$
B=\sum_i Q_i(v_i-\ell_i)+Q_n u s,\qquad
T_{\rm loaded}=T_e+\tfrac12 M\theta\|\dot B\|^2+T_{\rm spin,load}.
$$

This follows by separating the two centers and removing motion of their common center. Choose $\theta'=\theta/\lambda$ and $m'=M'\theta'/(1-\theta')$. Keep the load's central rotational inertia fixed. Use $s'=\lambda s$ and scale any hidden spring reference history by $\lambda$, stiffness and viscous damping by $1/\lambda^2$. Then $B'=\lambda B$ and the kinetic, spring and dissipation functions coincide in the original coordinates. For a rigid load simply omit the slide terms.

The reduced equations agree at every state, including the unactuated base rotation. Identical motor laws, joint armatures and initial drive states preserve equality. With zero linear momentum, $d=C-D-\theta B$ in the loaded phase and $d=C_e-D$ in the empty phase, where each total center is constant in its own phase. The loaded centers agree for matched pickup origins since $\theta' B'=\theta B$. Consequently base poses, accelerations, hinge histories and drive signals agree under **any shared command**. For adaptive policies, couple random tapes and observation noise. Equal histories induce equal next commands and stopping decisions, so adaptation cannot separate the pair.

The cargo center is $C+(1-\theta)B$. For displacements from pickup we obtain

$$
\Delta x_{\rm load}'=\rho\,\Delta x_{\rm load},
\qquad \rho=\frac{\lambda-\theta}{1-\theta}>1.
$$

For a common goal $g$ and first displacement $y$, the triangle inequality applied to $\rho(y-g)-(\rho y-g)$ gives

$$
\max(\|y-g\|,\|\rho y-g\|)\ge \frac{\rho-1}{\rho+1}\|g\|.
$$

This geometric bound holds path by path including at an adaptive stopping time. If the tolerance is smaller, success on both is impossible and the average success probability on an equally likely pair is at most one half. There is no assertion that the minimax point $2g/(1+\rho)$ is reachable.

## 3. Two ways the ambiguity can break

**A support.** Constrain one point $p$ on the empty base, still allowing all rotations. If $R=Q_0$, the metric gains the energy $M\|\dot D-\dot R p\|^2/2$ relative to free translation. The multiplying mass differs in the pair. In particular if an isolated shape velocity at fixed $R$ moves the empty center, the two full supported metrics differ for *any* common $p$. This observation alone does not guarantee different measured outputs along a particular trajectory. We test the response and solve a rank-conditioned inverse problem below.

**A branch.** Consider the translation-eliminated empty metric, retaining base rotation as a coordinate. For incomparable joints $i,j$ with independently driven, uncoupled armatures let $h_i,h_j$ be their home partial derivatives of $D$ at fixed base attitude $I$. Before removing translation their mixed kinetic coefficient at fixed base vanishes because their moving subtrees are disjoint. Subtracting $M\|\dot D\|^2/2$ gives

$$
H_{ij}^{\rm reduced}(0)=-M h_i^\top h_j.
$$

For $h_i^\top h_j\ne0$ it is impossible to keep the same tree, center derivatives and whole reduced metric while changing $M$. Thus the particular chain construction cannot extend unchanged to a generic fork. The controller never reads the metric. The identity does not establish complete observability from a free branch. A [unit test](../tests/test_pivot.py) checks this coefficient against a separately computed subtree Jacobian and Schur complement.

## 4. A linear inverse for hinge lines on a tree

Condition here on the correct parent map, signed home axes $w_i$, home center $c$ and derivatives $h_i$ of the normalized center. Estimate these from free motion by the [center method](../weave/THEORY.md) with a cubic initializer. Work in the start frame of each empty stroke. Estimate the hidden pivot by $d(t)-d(0)=(I-R(t))p$ with $R(0)=I$, requiring three independent columns after filtering.

Let $o_i$ be a home point on hinge $i$ in base coordinates and $o_0=0$ for the base, with index 0 used only for the base in this derivation. An axial shift can make the normalized subtree first moment about $o_i$ perpendicular to $w_i$, since the subtree has positive mass. In this convention $t_i=-w_i\times h_i$ and $t_0=c$. For every node define

$$
\ell_i=t_i-\sum_{k\in\mathrm{children}(i)} t_k,\qquad
D=\sum_i Q_i\ell_i,\quad
X_i=\sum_{j\in\mathrm{subtree}(i)}Q_j\ell_j,\quad
s_i=(Q_{\mathrm{parent}(i)}-Q_i)o_i.
$$

Here $Q_i=Q_{\mathrm{parent}(i)}\exp([w_i]_\times q_i)$. The symbol $s_i$ denotes a moving origin contribution, distinct from cargo slide $s$. The telescoping formula for $\ell_i$ is the normalized coefficient of $Q_i$ in the empty center. Local angular velocity satisfies $[\Omega_i]_\times=Q_i^\top\dot Q_i$.

**Momentum equation.** There are constant symmetric matrices $J_i$ common to both regimes such that with $\delta=1$ when pinned and 0 in free flight,

$$
\sum_i Q_i J_i\Omega_i+
\sum_{i\ne0}\big(s_i\times\dot X_i+X_i\times\dot s_i\big)
=D\times\dot D-\delta(D-Rp)\times(\dot D-\dot R p).
$$

To see this, expand the normalized angular moment $\sum_k f_k(x_k-d)\times(\dot x_k-\dot d)$ plus the links' own central spins. In the tree expansion of $x_k-d$, a strict ancestor $i$ contributes $Q_i(o_a-o_i)$ where $a$ is its child on the path to $k$. Incomparable nodes have no cross term. For every strict ancestor of $j$, its coefficient is identical for every descendant of $j$ including $j$ itself. Thus the cross terms with node $j$ use $Q_j\ell_j$ paired with the sum of its strict ancestor displacements. That sum telescopes to $Q_j o_j+\sum_{i\preceq j,\ i\ne0}s_i$, including the incoming edge of $j$. The part in the same frame as $Q_j\ell_j$ contributes to a symmetric spin matrix by the identity

$$
a\times(\omega\times b)+b\times(\omega\times a)
=(2(a^\top b)I-ab^\top-ba^\top)\omega .
$$

Collect all same-frame terms in $J_j$ and exchange the remaining sums to obtain the left side. To center angular momentum subtract $D\times\dot D$. For the pinned stroke add back the orbital moment about the pivot. Torque about that point is zero and the stroke starts at rest. Zero angular momentum about the free center follows in free motion from rest. This proves the equation.

Stack the two records as $A j+O o=b$ and remove $A$ by orthogonal projection. Every axial displacement vanishes from $O$. **Rank $2n$ of $(I-AA^+)O$ identifies all $n$ hinge lines in this linear system**, since exactly the $n$ axial null directions remain. No unique recovery of the nuisance inertias is needed. In a free chain the transformed origins move as $o_i'=\lambda o_i+(1-\lambda)\sum_{k<i}\ell_k$ in chain coordinates. A nonaxial change gives a free-only ambiguity. In finite data even a true null singular value may be lifted by tiny perturbations. Numerical rank alone cannot certify information.

## 5. One grip after release

For candidate holder $j$ let $L_j=\sum_{i\preceq j,\ i\ne0}s_i$ and $p_0$ be the nominal home cargo position. With zero pickup displacement, $s(0)=0$, $D(0)=c$ and the starting pose used as origin, center conservation yields

$$
-d-(D-c)=\theta\{L_j-(D-c)\}+(Q_j-I)(\theta p_0)+Q_j u\,\theta s(t).
$$

Rotate by $Q_j^\top$ before applying a temporal second difference. If the slide direction is correct, projection perpendicular to it leaves four linear columns. The fraction is unique for this holder and direction precisely when its projected column lies outside the span of the other three. [The solver](geometry.py) estimates the unknown direction from a rank-one residual, refines it locally and chooses the holder with smallest projected residual. The direction, topology, competing holders, finite differencing and feedback stopping rule bring their own failure modes. The delivery rates are simulation evidence, with no general guarantee for those steps.

## Related work and reproducibility

Free-floating dynamics and dynamical equivalence have extensive precedents. See [Mapping a Space Manipulator to a Dynamically Equivalent Manipulator](https://publications.ri.cmu.edu/storage/publications/pub_files/pub3/liang_bin_1996_1/liang_bin_1996_1.pdf), the [spacecraft-manipulator dynamics tutorial](https://www.frontiersin.org/journals/robotics-and-ai/articles/10.3389/frobt.2018.00041/full) and [Naveen, Shah and Misra on momentum-based minimal parameters](https://arxiv.org/abs/1809.00367). [Moor](../moor/THEORY.md) studied a related ambiguity with planar sliders. The specific questions here concern equal onboard histories with unequal payload displacements, and recovery of hidden spatial lines by changing a support condition. Priority and hardware validity remain open. [Numerical checks and replay instructions](README.md).
