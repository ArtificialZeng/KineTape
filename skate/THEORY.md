# When one scalar support condition breaks a free-flight ambiguity

[Evidence](README.md) · [Main protocol](PROTOCOL.md) · [Transfer protocol](TRANSFER.md) · [Previous construction](../pivot/THEORY.md)

## 1. Identifying one missing scale

Consider the [Pivot family](../pivot/THEORY.md) of spatial chains in zero gravity. The unknown empty mass changes from $M$ to $M/\lambda$, the normalized empty center function $D(q,R)$ stays fixed and the **whole kinetic metric after eliminating translation** stays fixed. After a terminal pickup the load fraction changes from $\theta$ to $\theta/\lambda$. The free base and hinge observations agree for every common policy while cargo displacements differ by a factor $(\lambda-\theta)/(1-\theta)$. Let $d$ denote the base sensor position, $R$ its attitude and $C=d+D$ the empty center. Orient the start frame so $R(0)=I$.

**Proposition.** In the empty phase, allow a point $p$ fixed in the base to slide on a fixed frictionless plane of unit normal $n$, with no reaction couple. This is one scalar bilateral constraint. Suppose the noise-free motion reveals a nonzero center acceleration, the point equations below have column rank three and there is a nonzero change in normalized angular momentum about the center during the episode. Then two distinct members of that family cannot have identical supported sensor histories, even allowing the guide's normal and point to be unknown. The ideal kinematic observations here are continuous and bias corrected. Without a guide, the specified free observations alone cannot distinguish these members. Thus one constrained coordinate is sufficient under these conditions and zero is insufficient **within this intervention class and family**.

**Proof.** All external forces sum to a reaction along $n$. Therefore $\ddot C$ determines the normal up to sign wherever it is nonzero. Since $n^\top(d+Rp)$ is constant, the point is determined by

$$
n^\top(I-R)p=n^\top(d-d(0)).
$$

Time differences of order two remove the unknown initial velocity and constant origin. The rank condition concerns the resulting equations. Both $n n^\top$ and $p$ must agree if two histories agree. Set $b=D-Rp$ and $U=n n^\top\dot b$. The normal component of center velocity is $U$ and any tangential center velocity is constant. Hence $\ddot C=\dot U$.

Write $H$ for angular momentum about $C$ **divided by empty mass**. Moment balance and integration by parts give

$$
\dot H=-b\times\dot U,\qquad
H(t)-H(0)=-[b\times U]_0^t+\int_0^t\dot b\times U\,d\tau .
$$

Every term on the right is shared across the pair. Physical angular momentum about the center is the derivative of the translation-eliminated kinetic energy under an added common instantaneous angular velocity of all links. This is a kinematic identity at a given configuration and rate, even during support. The metric equality therefore makes the *unnormalized* angular momentum identical for the same rotations and rates. Dividing by mass would give $H'=\lambda H$. A nonzero change on the right forces $\lambda=1$. This closes the contradiction. The free impossibility is the prior construction. No calibrated action, torque sensor or known force magnitude is required by this argument.

The proof says nothing about uniqueness across every possible topology. A reaction through the center, a motion with insufficient rotation, or an unmodeled contact moment can defeat the test. A sliding guide permits reaction in either normal direction. An ordinary unilateral touch is a different device.

## 2. Turning the balance into a line estimator

Use the notation of [Pivot section 4](../pivot/THEORY.md). For an empty tree the normalized angular momentum has the form

$$
H=A j+O o-D\times\dot D,
$$

where $j$ stacks symmetric inertia nuisance terms and $o$ stacks one home point per hinge. Both $A$ and $O$ depend on the measured rotations and the identified center coefficients. Stack the free rows with the guide rows after adding the right-hand side of the integrated balance to $D\times\dot D$ in the guide rows. Subtract each guide component's temporal mean to eliminate its integration constant. Project out $A$. Rank $2N$ in the projected point matrix recovers all $N$ lines modulo shifts along their own axes. This additional rank condition supports inversion beyond resolving one scale.

[The implementation](identify.py) takes the dominant right singular vector of temporally differenced center displacements as the normal, computes the point by least squares, uses a fourth-order centered stencil for rates and integrates the cross term by Simpson quadrature. [The witness check](witness.py) separately sums orbital momentum and central spins from the known mass distribution in the evaluator. Its relative discrepancy is a trajectory norm after subtracting the initial value. It uses the 48 earlier pairs with a **new** guide intervention and noise-free sensors. It does not use the noisy delivery data.

## 3. Deciding whether to engage

Before pickup, for each possible holder $j$ form the [unrestricted lever design](../weave/THEORY.md) along its ancestor path. On the observed empty free motion, remove the root and path columns from the filtered center column by least squares. Use the minimum residual standard deviation over holders. If one path spans the entire serial chain the score vanishes algebraically. On a fork an off-path response can survive. Shrinking a side link's transverse first moment can make the score arbitrarily small with the same graph. The score is a warning based on possible future holders. It does not certify the future excitation.

Below 85 µm the controller chooses the guide and builds a three-direction excitation in port coordinates from the measured free angular response. Otherwise it fits lines on free data alone. The guide permits two translations and three rotations. It is engaged at home after settling. On release the physical motion continues. With near-zero joint speeds, the estimated center velocity immediately after the synchronized pickup is

$$
V=nn^\top\{\omega\times(c-p)\}+\theta\,\omega\times(p_0-c),
$$

with all quantities in pickup axes, $c$ the empty home center and $p_0$ the nominal object center. This neglects remaining tangential velocity and hinge rate after settling. Those approximations can matter when the required tolerance is 1 mm.

## 4. A model of a hidden moving mass

Let $Q$ be the estimated holder rotation, $a=Qu$ the rotating unit slide direction and $s$ its displacement. Write $g=L+(Q-I)p_0-(D-c)$ for the nominal change of the load position relative to the empty center. $L$ sums the moment-arm contributions along the identified path. Let $m$ be load mass. In free motion after pickup the cargo displacement is

$$
y(t)=Vt+(1-\theta)(g+a s).
$$

A spring with reference $\ell(t)$, stiffness $k$ and damping $b_s$ acts along the slide. Dot Newton's equation for the cargo with $a$, using $a^\top\dot a=0$ and $a^\top\ddot a=-\|\dot a\|^2$. The mass governing the relative equation is $\mu=m(1-\theta)$. Hence

$$
\ddot s+\Gamma\dot s+(K-\|\dot a\|^2)s=K\ell(t)-a^\top\ddot g,\qquad
K=k/\mu,\quad\Gamma=b_s/\mu .
$$

Only ratios to reduced mass are estimated. Define $G=[L-(D-c), Q-I]$, $x=(\theta,\theta p_0)$ and $z=\theta s$. The integrated observation $Y=-d-(D-c)$, with displacement origins removed, equals $Gx+a z$ up to an affine function of time. The solver fits second differences. With sample spacing $\Delta$, $h=K\Delta^2$ and $v=\Gamma\Delta/2$, the centered difference of the unexpanded vector equation gives

$$
(a_i^\top a_{i+1}+v)z_{i+1}=(2-h)z_i+(v-a_i^\top a_{i-1})z_{i-1}
+h\theta\ell_i-a_i^\top(G_{i+1}-2G_i+G_{i-1})x .
$$

[The fit](spring.py) initializes a change point from a step regression on the axial equation. It solves the banded recurrence and its parameter sensitivities during nonlinear least squares. The initial condition uses a co-moving pickup with zero slider speed. Two agreeing valid estimates are required. The estimator assumes a first change during identification. Initial geometry errors, model mismatch and finite differences can produce locally consistent wrong fits.

## 5. An unexpected change while carrying

Given measured encoders and attitude on a correction, predict the corresponding integrated inertial observation. Test the residual against a response to a new change in spring reference. [The original detector](watch.py) fits one step per correction, using a short constant-direction template and normalizing incomplete windows by the visible energy. The forward prediction retains the rotating axis. The reported residual reduction reuses this window after fitting. This is conditional reconstruction, with no future encoder or attitude prediction in this diagnostic.

For a separate [transfer experiment](TRANSFER.md) allow a monotone change over an unknown interval. With the fitted coefficients and measured motion fixed, subtracting the original recurrence cancels its forcing from $G$. **The remaining map from reference increments to sensor innovations is linear**, including for a rotating slide. Solve one banded system with multiple right-hand sides to obtain the dictionary $B$ of unit step responses. Stack second differences at 9, 32 and 74 ticks, weighted by the inverse $3/2$ power of the lag. For each sign $\sigma$ consider

$$
\min_{x\ge0}\ \|B x-\sigma r\|^2+\eta^2({\bf 1}^\top x)^2.
$$

Here $r$ is the stacked innovation and the penalty limits total inferred change. Each sign spans a convex cone. [The controller](changes.py) retains a single jump if it already reduces the multiscale residual norm below 52% of its original value. Otherwise it chooses the better signed fit, requiring a penalized norm below 88% of the original and a net shift above 1.7 mm. The 6 ms dictionary grid differs from the generator's 10 ms increments. Individual increments need not be unique. The inferred history is available after a correction, so a previous interval can be reconstructed before planning the next one.

The controller predicts an additional 200 ms under fixed hinges and constant body rate before declaring completion. Real simulation then continues for that period without feedback. The stop rule is fallible. No observed prefix can rule out a future arbitrary disturbance.

## Context

Planar calibration has substantial precedent, including [Kinematic Calibration Using a Plane Constraint](https://www.sci.utah.edu/~ikits/publications/Ikits_ICRA_97.pdf) and [dual-arm calibration with planar constraints and self-observation](https://arxiv.org/abs/2012.07548). [Space robot identification from momentum](https://arxiv.org/abs/1809.00367) also predates this project. The questions here concern the intervention rank for a specified ambiguity, a freely rotating and translating base with an unknown guide, and how a conditional dynamics model lets an agent revise its own estimate during transport. No priority claim or independent hardware validation is made.
