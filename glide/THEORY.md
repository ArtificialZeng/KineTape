# Ten simultaneous measurements of inverse dynamics

**Claim for review.** For every finite, fixed-base rigid tree in the class below, ten generic simultaneous measurements determine the *entire inverse dynamics function*, in exact arithmetic. Nine cannot suffice uniformly over this class, even with known geometry and adaptively chosen queries. The number counts full n-port vectors. It does not count scalar readings, images or elapsed control ticks. A particular tree or a particular maneuver may need fewer.

## Experiment and assumptions

* Each edge has one independent revolute or prismatic coordinate. The screws in port units are known for the dynamics stage. Gravity and the base frame are fixed. There is no contact force, coupling constraint, hysteresis, drive saturation or unobserved load.
* The unknowns are a general rigid inertia on each moving link and three independent terms per port, namely constant reflected rotor inertia, linear viscosity and a linear spring about the specified zero. The rotor contributes only a diagonal kinetic term. The unknown inertial coefficients may be redundant.
* A query supplies exact position, velocity, acceleration and the required motor effort vector for this state. The state variables range over a nonempty open set. “Generic” excludes an analytic null set in the product of the ten state spaces. No probability bound for noisy or correlated observations follows.
* The lower bound concerns a measurement oracle with these outputs. Additional measured motion between queries or known constraints on the physical parameters change that information model.

## Upper bound

**Linear representation.** The inertial contribution of a body is linear in its mass, three first moments and six symmetric second moments about a chosen body-fixed origin. For example, take a point of unit mass fixed at local coordinate x. Its world velocity and acceleration are affine in x, as are the columns of its translational Jacobian. Its generalized effort Jᵀ(a−g) is a degree-at-most-two polynomial in x. Integrating gives exactly the ten moment coefficients. Evaluating at 0, ±h eᵢ and h(eᵢ+eⱼ) for i<j is unisolvent for quadratics whenever h≠0. The implementation uses signed weights at these ten nodes. Fitted weights need not be positive physical masses. Including the three local motor terms gives a 13-column block.

**One row per leaf.** Fix a leaf and consider only its own motor's effort as a function of the state. No other link moves when only that coordinate varies. For a hinge, three distinct point masses on its axis each yield the zero local function, since their positions are independent of the hinge coordinate. Their moment vectors are independent by the Vandermonde determinant for degrees 0, 1 and 2 along a line. Hence the space of local scalar functions has dimension at most 13−3 = 10. For a slide its translational Jacobian column is independent of x, so this row uses only mass, first moments and the three motor terms. The dimension is at most seven.

**Ten states suffice simultaneously.** For an r-dimensional family of scalar analytic functions there are r independent evaluation rows. Otherwise the span of all evaluations would have a nontrivial annihilator, contradicting independence. Some r-by-r minor of the evaluation matrix is thus a nonzero analytic function. Ten generic states have rank r whenever r≤10. The same reasoning applies separately to each link when its descendants have been removed. The projection of the state domain onto the remaining joints is open. There are finitely many such tests, so a single generic batch passes all of them.

**Transfer lemma.** Suppose two local 13-vectors give identical effort at this leaf for every state. Their difference has identically zero local inverse dynamics. We show that all its remaining effects can be represented by adding a rigid inertia to the parent.

Write its signed energy as T = ½ vᵀM(q)v, U = U(q), including the rotor and spring. Its only dissipative term is b vⱼ. In the vanishing j-th Euler–Lagrange equation the coefficients of arbitrary accelerations give Mⱼₖ = 0 for every k. The entire time derivative of ∂T/∂vⱼ now vanishes. The remaining polynomial in v is

```text
−½ vᵀ(∂M/∂qⱼ)v + ∂U/∂qⱼ + b vⱼ = 0.
```

Thus ∂M/∂qⱼ = 0, ∂U/∂qⱼ = 0 and b = 0. By symmetry M has zero j-th column, too. The energies for all other coordinates are unchanged if we freeze joint j at zero with zero speed. The frozen link is rigidly attached to its parent, the rotor and spring supply no remaining effect, and its signed moments transform into another ten-vector on that parent. If the parent is the fixed base, the effect disappears. This proves the lemma without assuming that a fitted difference is itself a physical body.

**Induction.** Solve any local ten-row system that matches the leaf motor readings. Subtract that block's predicted contribution from every motor at the sampled states. Since its local function is correct everywhere, the transfer lemma says the residual is exactly the response of a smaller tree in the same linear class. Repeat in postorder. The assembled solution reproduces all motor efforts at *every* state. The algorithm in [ten.py](ten.py) implements this elimination. Applying the argument to one leaf at a time also covers an arbitrary number of branches from the base.

## Lower bound

The [exact witness](witness.py) fixes six hinges, masses represented by ten local nodes per body and three scalar motor terms per port. Its rotation axes are integer triples of norm three divided by three. Its anchor positions are integral. With quarter-turn angles the rotation matrices are rational. For the spring columns replace q by 2q/π, a fixed invertible rescaling. Gravity is 981/100. The script constructs the matrix by propagating point derivatives in reverse path order, independently of the floating-point world-twist implementation.

```sh
python -m glide.witness
# (60, 78) 55
```

Gaussian elimination over rational numbers gives rank 55 at ten explicit states. This is a lower bound on the dimension of the space of effort functions of that fixed tree. Nine queries give at most 54 scalar constraints. For any such transcript there is a coefficient perturbation invisible on those queries but visible at another state. Start inside the physically realizable parameter set. For example, strictly positive masses on all ten nodes allow small arbitrary weight perturbations, and the three motor parameters may also start strictly positive. A sufficiently small perturbation therefore yields two physical systems with identical observations and different inverse dynamics. For an adaptive deterministic protocol, identical answers induce the same subsequent queries. Conditioning on the chosen query history gives the same obstruction. The rank witness also persists generically on any open state domain by analyticity.

The dimension bound and the explicit witness together give a sharp worst-case count of ten. This does not assert unique recovery of individual physical inertias.

## What this means for first use

The [three-view argument](../nameless/THEORY.md) recovers link motions in its specified visibility model. Given exact encoders, two generic non-home configurations then distinguish the port screws under the [kinematic assumptions](../stranger/THEORY.md). Those two configurations can be the first two of the ten dynamics queries. The home cloud contributes no effort measurement. Neither the theorem nor the query experiment requires the robot to move between the supplied states. Interpolating independently chosen states is also different from collecting ten consecutive ticks. The [continuous experiment](README.md) logs 40–182 motor vectors and uses a different, overdetermined solver.

## Stopping for a specified maneuver

Stack the observed regressor rows X and measured efforts y. Stack the required rows Y of a proposed continuation. With exact consistent data every solution of Xθ=y agrees on Yθ exactly when ker X ⊆ ker Y, equivalently Y = Y X⁺ X. The superscript + denotes the Moore–Penrose inverse. For one prediction row z in this span and componentwise effort noise bounded by ε, the error of z X⁺ y is at most ε√m ‖z X⁺‖₂ for m scalar observations. This bound assumes exact X and z. It follows by Cauchy–Schwarz and is generally conservative.

The dynamic solver checks an approximate projection residual and a truncated-SVD version of this width, plus a fit residual, an IK tolerance and command limits. Incorrect inferred screws, velocity perturbations and rank truncation invalidate an unconditional bound. Six primary trials exceeded the meter-only width. Even an exact bound at the nominal path does not bound the displaced trajectory after an open-loop error.

## Context and scope

[Wensing, Niemeyer and Slotine](https://arxiv.org/abs/1711.03896) characterize unobservable inertial changes through transfers across joints. [Physical consistency](https://arxiv.org/abs/1701.04395) constrains inertial identification. [Data informativity](https://arxiv.org/abs/1908.00468) distinguishes information needed for a control task from complete identification. The finite simultaneous-query count and witness above are our derivation for the specified motor model. This is an internal argument open to review. We make no claim of priority for inertial transfer, linear regression, or the general concept of task-specific sufficiency.
