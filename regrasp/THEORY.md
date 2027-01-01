# One moving handoff identifies a support path and a mass ratio

[Experiment](README.md) · [Identification](fit.py) · [Transfer](plant.py) · [World model](world.py) · [Exporter](export.py)

## 1 · The invariant

A planar tree has one translational joint per edge, a common yaw, no external planar wrench and no payload slip during a grip. The same rigid object changes holders at the measured configuration $q_*$. Its center stays continuous. The old and new attachments can be anywhere on the tree. Neither a stop nor a previously known rigid offset between the grippers is required.

Use the [centered kinetic coefficients](../moor/THEORY.md) and express **all three modes in the same units** of empty home inertia $C$. Assume sufficient excitation to identify these coefficients, nonzero slide strokes, positive link masses and a nonzero vector from the empty center to the object at transfer. Let $M$ be empty mass, $x=C/M$, $m$ the load and $\theta=m/(M+m)$. Root the tree at the first holder. A subtree of mass fraction $F_i$ moves by $v_i q_i$ in body coordinates. The initial holder's slopes relative to the empty center are $z_i=-F_i v_i$. For the receiving holder they are

$$z'_i=z_i+P_i v_i,\qquad p'=p+(z-z')^\top q_*,$$

where $P$ indicates the unknown path and $p,p'$ are the respective home vectors of the payload center. These are complex numbers representing planar vectors. The last identity is continuity. The actual gripper may close at a variable offset.

Eliminating translation gives the first grip's increments above empty inertia

$$
D_{ij}=(\theta/x)\bar z_i z_j,\qquad
\ell_i=(\theta/x)\bar p z_i,\qquad
I_\mathrm{add}=(\theta/x)|p|^2+J_m/C .
$$

The second grip has the same formulas with primes. Form the row

$$g=\ell+q_*^\top D=(\theta/x)\overline{(p+z^\top q_*)}\,z^\top.$$

By continuity the unknown scalar multiplying the new row is **exactly the same**. Consequently

$$
R_i=\frac{g'_i}{g_i}=
\begin{cases}
1 & P_i=0,\\
-(1-F_i)/F_i & P_i=1 .
\end{cases}
$$

This is a real signed ratio of complex coefficients. Its negative entries give precisely the traversed joints. The empty diagonal $Z^0_{ii}=F_i(1-F_i)|v_i|^2/x$ supplies

$$s_i=D_{ii}/Z^0_{ii}=\theta F_i/(1-F_i),\qquad
\boxed{\theta=-s_iR_i\quad\text{for every changed edge.}}$$

One changed edge suffices in the ideal fit. A multi-edge path gives redundant tests. The sign, constancy on unchanged edges and common positive answer can all falsify the model. Angular rates, joint speeds, impact energy and absolute force units are absent from this identity. If the center is zero at transfer the row vanishes. A common support has no negative entry. Different payloads, slipping centers or changes in relative orientation need a different model. The [algebraic test](../tests/test_regrasp.py) exercises every mount including unchanged support on random trees.

## 2 · What the identified ratio buys

For nonzero initial home $p$, recover $A=(\theta/x)|p|^2=|\ell_i|^2/D_{ii}$ and $b=\ell/A=z/p$. The Gram ratios $Z^0_{ij}/D_{ij}$ equal $1/s_i$ if $i$ is an ancestor of $j$, $1/s_j$ in the reverse case, and $-1/\theta$ for disjoint subtrees. Fractions strictly decrease down a path. Thus the rooted topology can be read in ideal data. A disjoint pair may already identify $\theta$ before any handoff.

All $F_i=s_i/(\theta+s_i)$ follow, along with normalized strokes $v_i/p=-b_i/F_i$. The difference between each subtree fraction and its children's sum gives a link mass fraction. The first holder keeps the remaining mass. Any third holding point $K$ now has slopes $z_i+K_i v_i$. Neither a separate fit nor a separate physical trial on that link is required to calculate those slopes.

A global change of length with compatible inertias and actuators preserves the dimensionless observations. In the experiment the [initial clipped accelerometer](../cove/identify.py) supplies metric length. For example its empty slopes satisfy $w_i=p b_i$ off the package path and $w_i=p b_i(1-1/F_i)$ on it. Once the path is known any nonzero term determines $p$. Then $x=\theta|p|^2/A$. A uniform change of mass and force units remains unobservable. No inference of absolute kilograms is claimed.

### An interaction lower bound

The [Wake matched end chains](../wake/THEORY.md) have identical command-to-observation maps with a single holder and acceleration disabled before pickup. Their engine laws and stationary capture resets agree for any common adaptive command policy. Coupling policy randomness and measurement noise therefore keeps their histories identical. For target length $G$, gains $a,b$ multiplying the same normalized displacement force worst-case endpoint error at least $G|a-b|/(a+b)$. In both matched end families this exceeds 1 mm at 20 mm. Hence **zero holder changes cannot guarantee the task** under those observations, even with unlimited exploration. Reclosing on the same link gives the same coefficients. Conversely one change to any distinct holder resolves the ratio under the hypotheses above. This is a minimal interaction statement for resolving that ambiguity. Reachability, collision-free gripping, physical tracking and noisy conditioning are separate. It imposes no one-change requirement on identifiable trees or short tasks.

## 3 · Noisy inference and motion

The implementation uses [Wake](../wake/policy.py) to infer empty structure and pickup time. [Prism](../prism/model.py) parameterizes the remaining bodies. The ideal row identity constrains the estimator, which does not divide noisy fitted coefficients. For each candidate receiving link use $b'=z'/p=b_0+\theta b_1$, with $b_{0i}=(1-P_i)b_i$ and $b_{1i}=-P_i b_i/s_i$. With the weak acceleration columns $F_0,F_q$ of [Wake](../wake/drive.py), the added slide reaction divided by $A$ is

$$
\operatorname{Re}\left(\overline{b'_i}\left[F_0(1+q_*^\top b)+(F_q-F_0q_*^\top)b'\right]\right).
$$

This is quadratic in the one scalar $\theta$. Minimize squared residual by testing the interval endpoints and all real stationary roots of the quartic cost. Test all links and the no-change model. Fit the three stages jointly with shared empty mechanics, spin, drives and continuity. Each stage uses integrated yaw equations and smoothed force equations away from discontinuities. The controller uses a residual ratio and two-prefix stability heuristic. These are not confidence bounds.

At the switch the old and new payload translation Jacobians are $J,K$. In full generalized coordinates let $G_-,G_+$ be the mass matrices. Orthogonal projection in the physical kinetic metric onto the new constraint gives

$$G_+\dot q^+=G_-\dot q^-+m(K-J)^\top J\dot q^-.$$

Here $q$ includes free base coordinates. The yaw column acts on the same physical point and spin is unchanged. The projection preserves total momentum and cannot add energy. The evaluator checks both and records the residuals. It simulates ideal instantaneous clamping within the aperture. There are no finger collision geometries. The loaded center is unchanged, so the target's original position is carried into the new coordinates by solving $p'+z'^\top q_{\rm virtual}=p+z^\top q_{\rm pickup}$ with original yaw. The normal motion and pivot planner can then target the original placement.

## 4 · Untried joints as holders

At home the new mount is specified by the incoming edge index relative to the first holder. Given $z_K$, add the same orbital and spin increments to the empty $L,Z,I$. Model the new payload displacement as $(1-\theta)[e^{i\phi}(p+z_K^\top q)-p]$. The [inverse planner](world.py) lifts a prescribed path to yaw and shape through zero angular momentum, allowing passive rotation. With $R=e^{i\phi}$ the required inertial contribution at port $i$ is

$$
T_i=\operatorname{Re}\left[\bar R\ddot R\,\bar L_i+
\sum_j Z_{ij}\bar R\,\frac{d^2(Rq_j)}{dt^2}\right].
$$

The delayed reference equals $q_i+(T_i+D_i\ddot q_i+B_i\dot q_i)/K_i$ with rotor, damping and stiffness inferred from empty motion. The controller samples near the midpoint of the corresponding actuation interval. All commands and predicted yaw are fixed in advance. The comparison imposing zero yaw solves for a straight displacement $d$ with $\operatorname{Im}(L)^\top d=0$ and required target displacement. The skew contribution vanishes along this line. Some supports have insufficient travel for this stronger constraint.

## 5 · A runnable representative

Set $C=1$. Recover empty subtree first moments $H_i=\overline{L^0_i/v_i}$ and difference them to obtain the link first moments. Divide by inferred masses for home centers. Allocate the positive remainder of unit inertia after subtracting orbital contributions proportionally to link masses. This choice preserves the entire planar common-yaw law. It cannot recover the original split of central moments. Scale position servos by stroke and the grasped inertia by the specified multiplier. The [exporter](export.py) refuses nonpositive masses, central inertia budget or drive coefficients. Its gauge, arbitrary moment allocation and known common yaw are essential when interpreting the [blind rollout](FORECAST.md).
