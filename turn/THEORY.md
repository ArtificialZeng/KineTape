# When reaching every pose requires less information than predicting every effort

**A conditional separation for review.** Consider an unknown positive-mass rigid body with a positive definite central second moment, a known material marker and arbitrary body-frame force and moment applied at that marker. Assume a known uniform nonzero gravity field, rest initially, exact observations, no contact, no actuator bounds, known integration rule and no delays. A static balance measurement is supplied. A dynamic read is the pair of angular acceleration and marker acceleration at the beginning of a pulse from rest. Only the selected pulses are measured. Braking is open-loop. No other observation of motion is available.

With this interface, **two suitable dynamic reads generically suffice to prescribe a common exact rest-to-rest trajectory to any requested pose for every compatible body. Two cannot identify the complete dynamics. A third independent response suffices for the latter.** With only one read there are target orientations for which no common exact trajectory from rest is possible. The statement concerns trajectories shared by every compatible body, not an impossibility of terminal convergence by policies allowing different trajectories. No claim about arbitrary sensing protocols is intended.

## Recovering a plane without a model

Use initial axes as world axes. The center lies at c from the marker. Static balance gives mass m and the two components of c transverse to gravity. Apply exactly the static wrench plus a known couple b. The center has zero acceleration. The observed angular acceleration u satisfies J u=b for the unknown inertia J about the center. At that instant marker acceleration is −u×c, giving the third offset component provided u is not vertical. Taking b horizontal and nonzero guarantees this by u·b>0. The experimental policy usually chooses b parallel to the requested rotation vector and excludes a vertical response, an exceptional set for generic inertia.

For the semi-implicit body update with step h the first pulse leaves body angular speed h u and right-multiplies orientation by exp(h²[u]×). Use the new body-frame gravity balance. A second, **unmeasured** step with additional couple

```text
−b + h² u × b
```

produces acceleration −u by Euler's equation, leaving zero angular speed and the accrued rotation. The center remains still. There is no physical reset. Repeat from the new orientation with a second couple independent of b. The implementation takes the transverse part of the remaining rotation vector relative to u. It is nonzero when a turn outside the first axis is required, and cannot be collinear with b because b·u>0. Invertibility of J gives independent measured accelerations u,v.

Let P=span(u,v). We know the action of J on P by linearity. Any symmetric alternative differs by λnnᵀ for unit normal n to P. Every sufficiently small λ is physically realizable since the central second moment tr(J)Id/2−J is positive definite. The two histories, including the brakes, are identical. Accelerations outside P require a different moment for λ≠0 at rest. A third independent couple determines the remaining column.

## Acting with the missing coefficient

For angular velocity w and acceleration a in body coordinates the missing moment is

```text
λ [ n (n·a) + (n·w) (w × n) ] .
```

Thus all velocities and accelerations in P eliminate it. Let X,Y be an orthonormal pair in P. Any remaining rotation can be written as intrinsic X, Y, X turns. Move about one of these **body axes** at a time and bring angular speed to zero between turns. This works because three-dimensional rotations do not commute. A path whose instantaneous angular velocity stays in a plane need not have its net rotation axis in that plane.

For a sampled segment prescribe desired scalar rotation increments. Set the next angular speed to the increment divided by h along the chosen axis. With the finite difference for a, apply J a + w × (J w) at the center. Every term is known. Semi-implicit integration reproduces the prescribed increments exactly in ideal arithmetic. Only the action of J on P is required. At switches the previous segment ends at zero speed.

Choose the center trajectory independently with initial and terminal positions adjusted for the marker offset. Its required force is mass times center acceleration minus gravitational force. Express that force in body axes using the planned orientation and add c×F to the moment when commanding at the marker. Induction gives the same translation, rotation and final rest state for every compatible load. With known vertical translation only, no acceleration read is necessary, since the unknown vertical center component drops out of c×F. A general displacement restoring initial orientation can use a single measured direction to undo its pulse and move the center.

## Why the distinction is strict

With one response along u, any small symmetric difference D annihilating u is possible. The [one-axis argument](../transport/THEORY.md) forces common continuous motion to use that axis alone. In the discrete system, at rest the common angular acceleration must lie in span(u), since D a must vanish for every D. If w is already in that span the uncertain gyroscopic term vanishes, forcing the next acceleration into it as well. Induction confines every common rotation to the one-axis subgroup.

Even with a goal-dependent first couple, the body is unknown. For any fixed nonzero first couple and nonidentity requested rotation, generic physical J produce a response not parallel to the required axis. This follows by perturbing an interior inertia by a symmetric off-diagonal term. If the first couple is zero the response gives no inertia information. Thus two reads are necessary in the worst case for common-path coverage. For three-dimensional inverse dynamics the rank-one perturbation after two reads is a strict lower-bound witness for this same rest-pulse interface.

## A strong direct-path comparator

In the learned basis let x be the unknown last diagonal entry of J. Physical feasibility without support-radius restrictions is equivalent in the closure to S(x)=tr(J(x))Id/2−J(x) positive semidefinite. The allowed x form an interval. At an interior feasible point the derivative of S is diag(1/2,1/2,−1/2), with two positive and one negative directions. Congruence by the inverse square root of the interior S preserves these signs. The determinant therefore has two roots below and one above the interior point, with multiplicity. The upper two roots give the interval endpoints.

The direct path uses the midpoint completion, which minimizes worst nominal torque error for that fixed path. Its radius at each step equals the interval half-width times the norm of the bracketed coefficient above. The slower information requirement of a single prescribed path and the torque cost of changing paths are different questions. The tests use equal duration and explicitly report peak torque.

The underlying rotation factorization is classical. See [optimal attitude control with two rotation axes](https://epubs.siam.org/doi/10.1137/140986438) and [data informativity](https://arxiv.org/abs/1908.00468). The proposed result links identification of an unknown inertia action, exact pulse braking, and a common trajectory for the remaining physical ambiguity. It has not been independently reviewed. Full wrench authority on a free rigid body is a different experimental assumption from arm actuation.
