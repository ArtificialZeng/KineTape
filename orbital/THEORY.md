# Recovering an unseen translation by combining two momentum balances

[Results](README.md) · [Inverse](inverse.py) · [Main protocol](PROTOCOL.md) · [Pulse comparison](DIRECTION.md)

## What the observations can determine

Take a free body of mass $M$ carrying one rigid load of mass $m$. Write $\theta=m/(M+m)$, $E$ for the empty mechanism's center of mass and $B$ for the vector from $E$ to the load center. All vectors use fixed inertial axes aligned with the base at pickup. The load rotates with one unknown link and its center may translate in three dimensions. The derivation permits any sufficiently smooth translation consistent with the balances, including unknown forcing and changes in direction. Assume constant masses, a fixed central inertia in the holder frame, internal forces only during flight and no other unmeasured stores of angular momentum.

Let $D$ be the empty mechanism's center relative to its base sensor, $c=D(0)$, $v_b$ the initial velocity of that sensor, and $d$ its displacement obtained by integrating acceleration with zero initial velocity. Thus $E(t)-E(0)=v_bt+d+D-c$. [Weave](../weave/THEORY.md) and [Pivot](../pivot/THEORY.md) give the center model inferred from empty motion. In ideal continuous observations define

$$
Y=-d-D+c,\quad a=\theta B(0),\quad \beta=V-v_b ,
$$

where $V$ is the velocity of the total center of mass. Conservation of linear momentum gives

$$
\theta B=Y+a+t\beta.
$$

The unknown displacement $y$ of the **cargo center in inertial space**, measured from its pickup location, follows immediately.

$$
y=v_b t+\frac{\beta t+(1-\theta)Y}{\theta}.
$$

At synchronized pickup assume zero hinge and relative translation rates, base angular velocity $\omega$ and $W=[\omega]_\times$. Then $\beta=W(c+a)$. Our estimate of $v_b$ uses the [guide release](../skate/THEORY.md) and negligible tangential center velocity. Any unknown common initial velocity would shift $y$ by that velocity times $t$. Neither momentum balance can determine a common inertial boost.

## A linear inverse even when the load moves

Let $H$ be angular momentum of the empty mechanism about $E$, divided by $M$, evaluated on the **loaded** motion. Let $Q$ be the rotation of the holder relative to home, $\Omega$ its local angular velocity and $I$ the load's central inertia expressed at home. About the combined center the two centers contribute reduced mass times $B\times\dot B$. Dividing by $M$ makes its coefficient $\theta$. Hence

$$
H+QI\Omega/M+\theta B\times\dot B=\mathrm{constant}.
$$

Multiply by $\theta$, put $I'=\theta I/M$, substitute for $\theta B$ and absorb $a\times\beta$ into the integration constant. The only term quadratic in the measured history is known.

$$
\theta H+QI'\Omega+a\times\dot Y+\beta\times(t\dot Y-Y)
=-Y\times\dot Y+\mathrm{constant}.
$$

No force law, spring parameter, slide axis or event time occurs. The load law can change inside the observation window. There is no unknown position vector per frame in this inversion. With unsynchronized translation one could retain $\beta$ as three additional unknowns, subject to a stronger rank condition. That case is outside this experiment.

**Sufficient identification condition.** Fix an exact empty center and rotation model. Write $H=A j+O o-b$ with $b=D\times\dot D$ as in [Pivot](../pivot/THEORY.md). For each candidate holder build the following system, using the same unknowns $x=\theta j$, $z=\theta o$, $\theta$, $a$ and symmetric $I'$ across all segments. The free empty stroke starts at rest. On the supported empty stroke $h$ is the measured normalized torque integral from [Skate](../skate/THEORY.md). Let $Z=t\dot Y-Y$. Brackets denote the cross-product matrix.

| Segment | Left side | Right side |
|---|---|---|
| Empty free | $A x + O z - b\theta$ | $0$ |
| Empty guide | $A x + O z -(b+h)\theta$ | $0$ |
| Loaded | $A x + O z - b\theta + QI'\Omega - ([\dot Y]_\times + [Z]_\times W)a$ | $-Y\times\dot Y + [Z]_\times Wc$ |

Subtract the time mean of each spatial component separately on the guide and loaded segments, including their right sides. Each subtraction removes one segment's integration constant. Project out the columns for $x,z,I'$. If exactly one holder has a consistent system with $0<\theta<1$ and the projected four columns for $(\theta,a)$ have rank four there, the holder, fraction and trajectory are unique in this class. Indeed the physical parameters give a solution. Any second solution has the same holder by consistency and its difference lies in the kernel of those four columns, hence vanishes. Substitution recovers $B$ and $y$. Nuisance inertias and coordinates along hinge axes can remain ambiguous. Recovering translation **relative to the holder** additionally uses the recovered hinge lines. The rank statement concerns exact observations and gives no universal guarantee on noisy bodies.

## Why moving across the radius can help

Consider a short window with fixed nuisance quantities and known velocity history except for a constant initial error $\delta$ in the scaled radius $\theta B$. The resulting change in the orbital term is $\delta\times\theta\dot B$. Project out a constant angular momentum and set $v=\theta(\dot B-\mathrm{mean}(\dot B))$. The squared residual is

$$
\delta^\top G\delta,\qquad G=\int (\|v\|^2 I_3-vv^\top)\,dt.
$$

Two nonparallel centered velocities make $G$ positive definite. Motion along a single direction leaves that direction in its kernel. In particular, for a unit estimated radius $b_0$ and radial error $\delta=\rho b_0$, sensitivity is exactly $\rho^2\int\|b_0\times v\|^2dt$. For fixed centered velocity energy it is largest for transverse motion and zero for purely radial motion. This local statement explains a mechanism. It does not optimize finite motions with simultaneous uncertainty in all parameters.

[The matched trial](direction.py) estimates the radius and task Jacobian $J$ at the common decision point. Along uses the normalized minimum-norm preimage of $b_0$. Across chooses the leading right singular vector after projecting port space into the kernel of $b_0^\top J$. Both unit directions are in the row space of $J$. For the stronger direction $u$ with gain $g$, let $r$ be the weaker gain divided by $g$ and take a unit vector $n$ in the right null space. Replace $u$ by $ru+\sqrt{1-r^2}n$. Orthogonality preserves unit command norm and gives the same predicted displacement magnitude as the weaker direction. The actual nonlinear paths may differ. Both runs use the estimated radius at the common branching point for scoring. This controls the reference axis even when later estimates disagree.

## Estimation under sensor noise

The implementation estimates the tree from the empty multisine, then always uses one unknown scalar support. In the loaded inverse it averages rates in ten-sample blocks and first selects a holder by least squares with relative cutoff $10^{-5}$. This is the `linear_mm` comparator. Double integration accumulates accelerometer error. For the chosen holder it then fits a small correction to acceleration on each 60 ms interval. Write $G_c,H_c$ for the double and single integrals of these indicator functions. With coefficients $u$, replace $Y,\dot Y$ by $Y+G_cu,\dot Y+H_cu$. If $X=Y+G_cu+a+t\beta$, the derivative of the orbital term under a correction $du$ is

$$
-[\dot X]_\times G_c\,du+[X]_\times H_c\,du .
$$

Two regularized linearizations use products of block means in this Jacobian. The penalty weights on body parameters and acceleration corrections are $10^{-5}$ and $0.00065$ before squaring. At quiet correction endpoints a soft constraint favors $\dot X\approx\omega_{\rm now}\times X$, using a local slope over 60 ms. This assumes approximately settled relative motion. The initial probe uses no quiet prior. The endpoint sensitivity uses the trace of the position gradient times the inverse penalized normal matrix times the transposed gradient, square-rooted and scaled by $7\times10^{-7}$. It omits model selection error. Its scale and stopping thresholds are heuristics.

Delivery predicts a locally constant holder offset and fits rotation changes from measured increments. The controller uses up to six pulses or direct corrections and re-estimates after each. A full hold forecast assumes no further event, settled relative motion and approximately constant velocity. Any future hidden impulse can defeat a stop decision. Two identical histories can have different future internal thrusts. A freely rotating payload, an independent internal flywheel, multiple moving masses with their own orbital momentum or an unknown external wrench can invalidate the inversion itself.

## Relation to earlier research

Momentum-based identification has strong precedents. [Free-flying manipulator parameter identification](https://www.sciencedirect.com/science/article/pii/S0921889022001993) addresses inertial parameters of the coupled system. [Space manipulators with fuel slosh](https://ieeexplore.ieee.org/abstract/document/10058173) already eliminates unmeasured slosh states with a three-dimensional mass–spring–damper model. [Online grasped-object inertia estimation](https://arxiv.org/abs/2512.21886) also uses conservation in floating-base manipulation. The specific question tested here is recovery of an unknown translating center history by eliminating its translation law from the inversion, followed by a matched test of the direction of self-generated motion. No claim of priority or head-to-head superiority follows from these references.
