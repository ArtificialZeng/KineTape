# A virtual tree from the recoil of an unfamiliar mechanism

[Study](README.md) · [Control experiment](PROTOCOL.md) · [Delivery](DELIVERY.md) · [C++ engine](engine.cpp)

The key distinction is between inferring the scalar mass of each link and inferring a function that assigns kinetic energy to an arbitrary motion. We construct the latter. A second representation evaluates it without the link masses. All quantities below are divided by the total empty mass $M$ where appropriate. The common scale cannot be inferred by multiplying all inertial, damping and drive parameters by the same factor.

## 1. From centroidal momentum to the other rows of inertia

Assume a rooted tree of rigid links, one revolute hinge per edge and no extra rotor inertia for now. At a fixed configuration let $D$ be the center of mass relative to the base sensor. Measure positions $x$ from that sensor in base axes. Hinge $i$ has direction $a_i$, point $p_i$ and descendants $S_i$ including its moving link. Define a velocity field per unit joint rate

$$
v_i(x)={\bf1}_{S_i}(x)\,a_i\times(x-p_i),\qquad
u_i=\langle v_i\rangle,\qquad H_i=\langle(x-D)\times v_i\rangle ,
$$

where brackets average over mass elements, including the material inside spinning links. $u_i$ is the center derivative and $H_i$ the corresponding normalized angular momentum about the center. Denote the translation-eliminated matrix in base angular and hinge rates by $G$. Its first three rows are the angular momentum map, since the centered velocity field of a common unit turn $e$ is $e\times(x-D)$.

**Completion identity.** With $i$ an ancestor of $j$ (including equality),

$$
G_{ij}=a_i^\top H_j+[a_i\times(D-p_i)]^\top u_j-u_i^\top u_j .
$$

For disjoint descendants $G_{ij}=-u_i^\top u_j$. Fill reversed pairs by symmetry. These formulas fix **all remaining rows** given the hinge lines, center map and angular momentum columns.

Indeed, subtracting the center velocity from both fields gives $G_{ij}=\langle v_i^\top v_j\rangle-u_i^\top u_j$. On $S_j\subseteq S_i$ the velocity $v_i$ splits into $a_i\times(x-D)$ and $a_i\times(D-p_i)$. The two contributions are the first two terms above. Disjoint fields have zero uncentered inner product. This proof applies pointwise for arbitrary joint angles. A separate drive inertia that responds only to relative joint acceleration is invisible to these first three rows. [The audit](audit.py) therefore subtracts armature and eliminates translation by Schur complement on the evaluator side. [Our estimator](metric.py) uses neither those matrices nor their eigenvalues to fit the body.

## 2. Recovering the map from observations

We use [Pivot's center representation](../pivot/THEORY.md) and [Skate's one-coordinate guide](../skate/THEORY.md). Assume that the measured center response identifies the tree, signed home axes $w_i$, home center $c$ and home derivatives $h_i$. These are conditions on the data. A fixed multi-sine motion, a numerical search and a guide stroke do not guarantee them.

Let $o_i$ be a point on the home hinge in the start frame, $o_0=0$ at the root, $Q_i$ the rotation of frame $i$ from home and $\Omega_i$ its local angular velocity. Use the home axes as the coordinate basis for every frame. For the parent $\pi(i)$ write

$$
s_i=(Q_{\pi(i)}-Q_i)o_i,\qquad L_i=L_{\pi(i)}+s_i,\qquad L_0=0.
$$

A home point $x$ attached to the link is now at $L_i+Q_i x$ relative to the base sensor. Let $t_0=c$, $t_i=-w_i\times h_i$ for hinges and $\ell_i=t_i-\sum_{\pi(j)=i}t_j$. Then $D=\sum_i Q_i\ell_i$. Write $X_i=\sum_{k\in S_i}Q_k\ell_k$. For appropriate symmetric matrices $J_i$ the normalized centroidal angular momentum is

$$
H=\sum_i Q_iJ_i\Omega_i+
\sum_{i\ne0}\left(s_i\times\dot X_i+X_i\times\dot s_i\right)-D\times\dot D .
$$

It is linear in $J_i,o_i$ given the rotations and center coefficients. A free stroke from rest has $H=0$. A second stroke with an uninstrumented plane guide supplies the change in $H$ via the measured center motion and inferred constraint, leaving a constant removed by subtraction of the mean. See [the guide derivation](../skate/THEORY.md) for the torque integral. This intervention matters because the [free-chain counterexample](../pivot/THEORY.md) can defeat inference in uninterrupted free flight.

A sufficient condition for extrapolation is that the two-stroke linear system's nullspace contain only parameter changes producing identical hinge lines and identical momentum functions. For example, $7n+6$ independent columns suffice with $n$ revolute hinges and correct center coefficients. There are $9n+6$ unknowns. Axial shifts of the $n$ hinge points never affect $s_i$. For each edge, adding $I-w_iw_i^\top$ to its spin matrix and subtracting the same matrix from the parent's has no effect on angular momentum. The projector commutes with the hinge rotation and annihilates its relative angular velocity. These $n$ transfers are independent by stripping leaves, and independent of the shifts. At the stated rank they span the remaining kernel. The completion identity then extends the recovered angular map to $G$ at every pose. We use truncated least squares with relative cutoff $10^{-5}$. Measured prediction accuracy is separate from this exact sufficient condition.

## 3. Why a simulator can put all scalar mass at the root

An implementation needs velocities and generalized forces as well as $G$. Consider physical link $i$ with normalized mass $f_i$, first moment $b_i$ of its **home material coordinates**, and inertia $S_i^0$ about that home origin. Write $F_i$ for its subtree mass fraction and $P(o)=\|o\|^2I-oo^\top$. Choose the axial gauge on each $o_i$ so that the subtree first moment about that point is perpendicular to $w_i$. Thus that moment is $t_i$. Telescoping gives

$$
b_i=\ell_i+F_i o_i-\sum_{\pi(j)=i}F_j o_j,\qquad
S_i^0=J_i+F_i P(o_i)-\sum_{\pi(j)=i} F_jP(o_j).
$$

The second equality defines a physical representative of $J$. Write $d$ for the base sensor's inertial position and $v_i=\dot d+\dot L_i$. Twice the normalized energy of that physical link is

$$
f_i\|v_i\|^2+2 v_i^\top\dot Q_i b_i+\Omega_i^\top S_i^0\Omega_i .
$$

Substitute both equalities and collect by edge. All terms depending on nonroot subtree mass $F_i$ combine to

$$
F_i\left(\|v_i+\dot Q_i o_i\|^2-
\|v_{\pi(i)}+\dot Q_{\pi(i)}o_i\|^2\right)=0.
$$

The two velocities coincide at the hinge. Since $F_0=1$, the **whole physical tree** has the same kinetic energy at every state as

$$
2T/M=\|\dot d\|^2+\sum_i
\left(2 v_i^\top\dot Q_i\ell_i+\Omega_i^\top J_i\Omega_i\right).
$$

The spin transfers above preserve this expression too. This is an algebraic representation. Its virtual links have zero scalar mass, generally nonzero first moment and potentially indefinite individual inertia. They cannot be manufactured separately. The engine assembles the full system before factorization. Loss of positive definiteness or divergent rates rejects a prediction. The equality of energies implies equality of continuous mechanical dynamics for the specified zero-gravity, contact-free mechanisms under equal generalized forces. It provides no collision geometry.

For implementation set $e_i=Q_i\ell_i$, $I_i=Q_iJ_iQ_i^\top$, $\omega_i=Q_i\Omega_i$ and $\alpha_i=\dot\omega_i$. The net inertial force and moment about a fixed origin of a virtual link have the form

$$
f_i^{*}={\bf1}_{i=0}\dot v_i+\alpha_i\times e_i+\omega_i\times(\omega_i\times e_i),
$$

$$
n_i^{*}=(d+L_i)\times f_i^{*}+e_i\times\dot v_i+
I_i\alpha_i+\omega_i\times I_i\omega_i .
$$

These follow by differentiating $P_i={\bf1}_{i=0}v_i+\dot e_i$ and $N_i=(d+L_i)\times P_i+e_i\times v_i+I_i\omega_i$. The mixed velocity terms cancel. Sum over subtrees before projecting moments onto hinge lines. [The engine](engine.cpp) chooses instantaneous axes aligned with the base, isolates the bias forces with zero accelerations, fills the symmetric acceleration matrix by columns, solves by Cholesky and integrates with four stages. It has no simulator state access. [The exact-parameter tests](../tests/test_chord.py) check this representation independently of statistical identification.

## 4. Identifying the drives and imagining failure

On the empty free stroke choose the inertial origin at the fixed total center, so $d=-D$. Differentiate the inferred virtual momenta and sum their moments about each hinge. [Drive fitting](drive.py) regresses the normalized required torque on filtered position error, negative joint velocity and negative joint acceleration. A scalar search per port fits an effective first-order lag between 4 and 80 ms. The history is smoothed after differentiation, with a small second-order correction for the sampling interval. This is a numerical approximation. The independently fitted lag describes the sampled response and can differ from an actuator's nominal time constant. MuJoCo's [position servo](https://mujoco.readthedocs.io/en/3.2.3/XMLreference.html#actuator-position) supports a first-order activation filter. We use the independently implemented exponential response during virtual integration.

Power loss sets the fitted position and damping gains on indicated ports to zero, keeping the joint and armature in the equations. A servo commanded to its home position would resist departure. A free hinge can instead exchange momentum with the rest of the body. The bounded planner optimizes three waypoints by finite-differencing the predicted attitude residuals. All virtual trials start from the estimated release condition. The controller gets no post-cut readings. This is a known intervention at an identified port. Fault discovery and arbitrary damage are separate problems.

## 5. Moving cargo as a second use of the world

The [Orbital inverse](../orbital/THEORY.md) provides the holder, fraction, initial location and 3D translation $s$ in holder axes, with a trajectory reconstructed through the current observation. For a translation vector $B$ from empty center to load center the normalized energy contribution after eliminating global translation is $\theta\|\dot B\|^2/2$ plus the central rotational energy divided by empty mass. This yields both the augmented matrix and the zero angular momentum response to joint rates $-G_{bb}^{-1}G_{bq}$, with $b$ denoting the base turn block. We use this local approximation for a transverse sensing direction and initial correction, then simulate the full trajectory.

The causal forecast needs an additional assumption beyond trajectory reconstruction. Infer a local compliance model $Q^\top\ddot y=-K(s-r)-C\dot s$ with $K,C$ normalized by cargo mass and $r$ an unknown moving equilibrium. Differences over 50 ms cancel a constant $r$. Six reweighted least-squares steps downweight changes, followed by symmetrization and an eigenvalue floor. The latest observed offset initializes the equilibrium for a forecast. Unknown future shifts can invalidate it immediately. [The separate protocol](DELIVERY.md) tests this explicitly.

## Prior work and scope

[Continuous self-modeling](https://pubmed.ncbi.nlm.nih.gov/17110570/) already connects self-discovery and adaptation to damage. [Space manipulator identification](https://doi.org/10.1016/j.robot.2022.104310) reconstructs joint-space dynamics using conservation laws. [Free-swinging failures](https://doi.org/10.1155/2019/2679152) are an established problem. The [centroidal momentum matrix](https://www.ambarish.com/paper/20080707_Orin_Goswami_momentum_matrix_IROS2008.pdf) and composite rigid-body algorithms give closely related structure. Our test combines unknown connectivity, inference of hinge lines from a guide, a zero-link-mass realization, uncalibrated drives, a known edit without damaged observations and a one-shot action. The comparisons are internal ablations, with no claim of priority or superiority to published systems.
