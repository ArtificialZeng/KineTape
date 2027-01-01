# Preload · The cost of waiting to attach an auxiliary mass

[Study](README.md) · [Exact count and witness](bounds.py) · [Numerical tests](../tests/test_preload.py)

## 1 · An exact count for a restricted control problem

Consider two [opposite-end chains](../ballast/THEORY.md) with target fractions $0<\theta_L<\theta_H<1/k$ and the same multiplicative change $k>1$ in that fraction when a helper attaches. Empty readings agree, the two single-target responses agree, and so do the two assisted responses. A matched helper of mass $m_A$ relative to the target $m_B$ is obtained with

$$m_A/m_B=(k-1)/(1-k\theta).$$

These masses can differ between the two candidate worlds. The helper mass is unknown to the robot. Reduced spin increments must also match. One can choose the same kilograms across two otherwise uncalibrated worlds by multiplying all masses, inertias, drive forces, stiffnesses, damping and armatures in one world by a common positive factor. This last observation assumes no absolute force or spin calibration. The generated matched benchmark need not use that rescaling.

Suppose assistance can start only **after** target pickup, at most one helper at a time. The target remains attached. Require all helper exchanges to take place at zero velocity and forbid further accelerometer readings. Coupling any policy randomness makes histories identical by induction under [Ballast's assumptions](../ballast/THEORY.md). The equality includes initial capture from rest of the incoming target, since the reduced metrics before and after determine the momentum reset. The following result concerns a common policy required to succeed on both worlds.

Project the two target displacements onto the requested direction and call the coordinates $u,v$, in the light and heavy world respectively. Define

$$
F=1/\theta_L-1,\quad H=1/\theta_H-1,\quad d=k-1,
\qquad a=H/F,\quad b=(H-d)/(F-d).
$$

The opposite-end invariant $\theta p$ is shared. Within an ordinary interval $\Delta v=a\Delta u$, and within an assisted interval $\Delta v=b\Delta u$. This follows by multiplying the same normalized stroke by the gains $F,H$ or $F-d,H-d$. In particular $0<b<a<1$. Allow arbitrary strokes, instant rest, no joint bounds, and ignore transverse motion and heading. Let the desired progress be $G>0$, endpoint tolerance $0\le\epsilon<G$ and corridor allowance $\tau\ge\epsilon$. Both coordinates must remain in $[-\tau,G+\tau]$ and finish within $\epsilon$ of $G$.

**Claim.** The minimum number of assisted intervals in this scalar relaxation is

$$
N_*=\left\lceil\frac{[G-\epsilon-a(G+\epsilon)]_+}{(a-b)(G+2\tau)}\right\rceil.
$$

**Necessity.** The contrast $v-au$ starts at zero, is constant in every ordinary interval, and increases by $(a-b)(u_\mathrm{start}-u_\mathrm{end})$ on each assisted interval. The corridor caps this increase at $(a-b)(G+2\tau)$, even for an oscillatory stroke. The required final contrast is at least the numerator. This bound also applies to the original rest-constrained problem since projecting and relaxing removes constraints.

**Sufficiency in the relaxation.** When the numerator is zero, move directly to $u=G+\epsilon$. Otherwise divide the required contrast equally among $N_*$ intervals. Before each one, move normally to $u=G+\tau$. Under assistance decrease $u$ by the allocated contrast divided by $a-b$. This never leaves the corridor. Throughout the construction $v=au+z$ with $z$ between zero and the required contrast, so $v\ge-\tau$ and $v\le G-\epsilon+a(\tau-\epsilon)\le G+\tau$. Finish normally at $u=G+\epsilon$, giving $v=G-\epsilon$. Straight interpolation suffices. [Executable witness](bounds.py).

For fixed fractions with positive numerator, $a-b=d(F-H)/(F(F-d))$. The count therefore diverges as $1/(k-1)$ for weak assistance. This result does **not** cover moving exchanges, a known absolute force, an extra sensor, a target that can be detached, or a guarantee for only one known world.

For the historical far receiver 2261017, the two fractions are 0.16179634 and 0.39815413. The actual helper of 0.670734 kg on the heavy receiver gives $k=1.12188284$. Complete a hypothetical ambiguity pair by assigning its light partner the matching relative gain. With $(G,\epsilon,\tau)=(20,1,20)$ mm, the count is **13**. The previous controller used 49 cycles on that receiver. The 13 is for the two-world guarantee with the matched hypothetical partner. It is neither an empirical minimum of 49 nor a lower bound on every policy for the single recorded receiver. [Per-pair parameters](report.json) cover the far cases where both assisted fractions stay below one.

## 2 · A single earlier interval supplies a different equation

Allow one intact helper before target arrival. Use the order empty, helper alone, both, target alone. In an unresolved chain, fitting orbital coefficients in any common nominal scale gives $a_A=D\theta_A$, $c=D\theta_{A+B}$ and $b_B=D\theta_B$. Unchanged payload masses imply

$$
\frac{a_A}{D-a_A}+\frac{b_B}{D-b_B}=\frac{c}{D-c}.
$$

The unique solution above $c$ is [Overlap's conserved-mass solution](../overlap/THEORY.md). For $\max(a_A,b_B)<c<a_A+b_B$ it fixes the target fraction and metric scale. The two late-only histories lack the helper-alone coefficient. This change in access replaces arbitrarily many late intervals with one earlier interval **in the ideal experiment with exact identification and feasible excitation**. No assistance cannot attain a positive required contrast in the original pair. Weak helpers make the scale equation ill-conditioned in noise. No uniform finite-noise speedup follows.

## 3 · Avoiding a point estimate of arrival

Write $V(t)=e^{i\phi(t)}(1+\beta^\top q(t))$, $p$ for the physical socket home, $R$ for release, $T$ for target capture and $E$ for the endpoint. With zero total momentum, rest at release and coincident loads, the target displacement is

$$
X(T) = p\left[(1-\theta_{A+B})(V(R)-V(T))+
(1-\theta_B)(V(E)-V(R))\right].
$$

For all candidate ticks in the recorded window let $m$ be the center of the real/imaginary bounding box of $V$. Replace the pickup coordinate for the single-target planner by

$$V_* = V(R)+\frac{1-\theta_{A+B}}{1-\theta_B}(m-V(R)).$$

The extra position error due solely to the unknown tick on that trace is bounded by $|p|(1-\theta_{A+B})\max_t|V(t)-m|$. For yaw use the midpoint of the observed angle interval and half its width. The bounding box need not be the minimum enclosing circle. The computation covers a sampled trace, without assuming that changing the real arrival time would reproduce that same trace.

The [controller](policy.py) realizes this virtual coordinate by the minimum-norm slide solution. Model error, noisy readings, unsampled motion, release drift and subsequent tracking error are outside the bound. In simulation residual velocity is retained. A gate adds a two-prefix plan discrepancy to the estimated positional spread and compares the sum with 0.55 mm, also requiring yaw spread below 0.004 rad. It can abstain. This gate does not certify future feasibility or measure posterior confidence.
