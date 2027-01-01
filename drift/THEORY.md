# Drift · What needs an action and what does not

[Study](README.md) · [Prospective protocol](PROTOCOL.md) · [中文](../docs/drift.zh-CN.md)

The controller has two identification problems. A continuously unobservable scale of the intact body need not matter for this task. A discrete uncertainty over which port still accepts commands does matter for diagnosis. Both statements can be made exact in restricted models.

## 1. A free chain can be simulated in arbitrary inertia units

Use the [Chord energy identity](../chord/THEORY.md) for an unloaded rigid serial chain in zero gravity. Number frames from 0 at the base to $n$ at the end, in mechanical order. Write $Q_i$ for rotations, $o_i$ for points on the home hinge lines, $o_0=0$, $\ell_i$ for the known center coefficients, $e_i=Q_i\ell_i$, $D=\sum_i e_i$, and $L_i=\sum_{j=1}^i(Q_{j-1}-Q_j)o_j$. Let $\Omega_i$ denote local angular velocity. Twice the kinetic energy per total mass after eliminating translation, without armatures, is

$$
\mathcal G(J,o)=\sum_{i=0}^n\left(2\dot L_i^\top \dot e_i+\Omega_i^\top J_i\Omega_i\right)-\|\dot D\|^2 .
$$

This is affine in the spin matrices $J_i$ and offsets $o_i$. A useful origin of this affine space has **identically zero reduced energy**, independent of pose. For $P(x)=\|x\|^2 I-xx^\top$, set

$$
o_i^*=\sum_{k<i}\ell_k,\qquad J_i^*=P(o_i^*+\ell_i)-P(o_i^*).
$$

Telescoping gives $L_i^*=\sum_{k<i}e_k-Q_i o_i^*$. The spin term at $i$ is $\|\dot e_i\|^2+2(\dot Q_i o_i^*)^\top\dot e_i$. Adding the origin term cancels the second summand and adds every earlier pair once with coefficient two. The sum equals $\|\dot D\|^2$ and the reduced energy vanishes.

**Scale law.** Interpolate or extrapolate about that point by any $\lambda>0$,

$$
(J',o')=(J^*,o^*)+\lambda\big((J,o)-(J^*,o^*)\big).
$$

The whole reduced metric scales by $\lambda$ at every configuration. Scale each rotor inertia, servo gain and damping coefficient by the same factor and leave its filter time constant alone. Every Euler–Lagrange equation for attitude and shape then scales by $\lambda$, including the velocity terms. At identical initial states and references the attitude, encoder and filter trajectories agree. The center coefficients did not change, so base displacement also agrees for matched initial center velocity. **This equivalence survives removing drive torques or freezing references at arbitrary times** since those edits commute with the scaling. [Executable construction](scale.py) and [tests](../tests/test_drift.py) compare the whole matrix and three kinds of motion at a factor of 3.7.

The zero point is a mathematical device, singular and unsuitable for forward integration. No claim that each scaled link is physically realizable is needed. The result does not transfer to absolute external forces, an added payload with a fixed calibration, unknown gravity gradients or contact. [Pivot](../pivot/THEORY.md) gives physically realizable related chains that disagree about a cargo displacement. For a generic fork, the fixed entry $-u_i^\top u_j$ for disjoint subtrees can exclude rescaling.

### When does the observation equation suffice?

Assume the true tree, signed axes and center coefficients have been recovered. Use free motion starting at rest, hence zero centroidal angular momentum. The momentum equation in [Pivot](../pivot/geometry.py) is affine in the $9n+6$ unknowns. For a serial chain the scale law supplies a homogeneous ambiguity in addition to $n$ axial offset shifts and $n$ transverse spin transfers described in [Chord](../chord/THEORY.md). The latter $2n$ independent directions preserve energy. Scale changes the trace of the home rotational block for a positive body, so it is independent of them. Fix this trace to any positive value. In these coordinates it is $\sum_i\mathrm{tr}(J_i)-2\|D(0)\|^2$. If the augmented matrix has rank $7n+6$, rank-nullity leaves exactly the energy-preserving directions. Thus the metric is unique in that convention. For a fork the same rank without a trace constraint suffices when attained. This is a sufficient conditional result, not a generic rank theorem.

[The fit](identify.py) chooses 0.22 m² on chains, uses no such constraint on a branching tree, and truncates singular values below a relative $10^{-6}$. The separate [drive fit](drives.py) uses inverse dynamics, a grid search for the lag followed by scalar refinement, and least squares for the other coefficients. The scale law does not prove convergence of topology search, drive identification or numerical differentiation. The reported scale alignment uses hidden physical matrices only for scoring.

## 2. When changing a command is necessary

Consider one healthy robot and $n$ alternatives in which a single port latches the last position reference during a constant-command interval. Assume no other change, identical initial states including the servo filters, and observations of motion only. The servo continues regulating, and its stale reference is the same constant. All $n+1$ histories are identical for as long as commands remain unchanged. This includes noisy measurement laws by coupling the noise. No amount of passive observation can identify a uniform label with probability above $1/(n+1)$. A hidden latch time within this plateau is itself indistinguishable from every other such time, even if the port is eventually identified.

More generally take a fixed observation horizon. On the healthy path, if $k$ ports have never been commanded away from their respective plateau values since the possible change, those $k$ latch worlds share its full history. This follows inductively for causal commands with matched random tapes. A uniformly correct policy must therefore depart on **every port** along that path.

**One simultaneous step suffices in an ideal model.** Assume continuous noiseless shape and attitude sensing, strictly positive gains, finite positive filter time constants, a nonsingular free reduced metric and no extra force. Give every channel a nonzero reference increment for a positive interval. If two worlds had identical motions, inverse dynamics would require identical joint forces. On a port stale in one and healthy in the other, subtract the first-order filter equations. After time $t>0$ the activation difference is $\Delta u_j(1-e^{-t/\tau_j})$. Identical angle and velocity would leave a nonzero drive torque difference, a contradiction. This separates all the alternatives in one simultaneous reference change. The argument also works for a smooth step of one sign by convolution. It gives no finite lower bound on separation in sampled noisy data, and covers neither unknown loss of power nor more general fault modes.

The implementation chooses signs among 64 possibilities. At the current posture let $H$ be the angular momentum rows, $B=-H_{\omega}^{-1}H_q$ the zero-momentum turn map and $g$ the local rotation still needed. Select the vector $s$ with components $\pm0.039$ rad minimizing $\|Bs-0.26g\|$. A 132 ms ramp followed by a dwell makes a 240 ms observation window. Each channel is excited and the predicted turn is directed toward the task. The move can increase actual error.

## 3. Diagnosis, planning and limitations

From recorded motion compute mechanical torque plus rotor inertia times acceleration. Subtract predicted healthy servo torque and divide each residual by the corresponding gain. Choose the channel with the largest smoothed residual energy. Compare the loss from removing drive torque with that from holding a filtered old command across a grid of possible onset samples. A low signal or insufficient relative fit returns the normal hypothesis. The procedure has fixed thresholds, one suspect port and a finite fault vocabulary. The [code](control.py) estimates rates at the observation boundary, recovers base spin from zero momentum and simulates bounded command paths on the inferred body. The last 1.2 seconds run without observations.

**An identification bound is not a control bound.** A common tape could conceivably succeed without separating the labels. For a restricted linear terminal model with additive contributions $v_j$, the healthy turn $y_0=\sum_j v_j$ and stale turns $y_j=y_0-v_j$ satisfy $\sum_j y_j=(n-1)y_0$. If every turn is within $\epsilon$ of $g$, the triangle inequality gives $\|g\|\le (2n-1)\epsilon$. This illustrative limit does not apply to arbitrary nonlinear paths with geometric phase. The shared optimizer is one empirical check, with three waypoints and one initialization. Its failures cannot rule out better common trajectories.

## 4. Context

Robot self-modeling has a long history, including [Bongard, Zykov and Lipson](https://pubmed.ncbi.nlm.nih.gov/17110570/). [Christidi-Loumpasefski and Papadopoulos](https://doi.org/10.1016/j.robot.2022.104310) address dynamic reconstruction for free-flying robots. [Active diagnosis by input design](https://web.mit.edu/braatzgroup/input_design_for_guaranteed_fault_diagnosis_using_zonotopes.pdf) explicitly considers systems that passive signals cannot separate. [Trajectory optimization for free-swinging faults](https://www.frontiersin.org/journals/mechanical-engineering/articles/10.3389/fmech.2026.1886046/full) includes spacecraft manipulator shutdown. The claims here concern the specified equivalence, action test and end-to-end experiment. There is no priority claim or head-to-head reproduction of those methods.
