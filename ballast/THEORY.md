# Ballast · A metric movement without resolving which body is moving

[Study](README.md) · [Protocol](PROTOCOL.md) · [Controller](policy.py) · [Companion identification result](../overlap/THEORY.md)

## A conditional separation

On a class of freely floating planar slide chains there is a nonzero lower bound on metric endpoint error with a fixed payload, even with adaptive control. Give the same controller a station supplying repeatable auxiliary masses at the payload center. Under the rest-to-rest and excitation assumptions below the ambiguity in the body can persist for every such experiment, yet **two scalar coefficients of motion suffice to cancel that ambiguity at the endpoint**. A common action trajectory can work on an entire continuous family. This is an algebraic reachability statement. The existence and accuracy of bounded trajectories for the actual nonlinear plant are tested separately.

There is a substantial external resource. The station supplies fresh masses at rest at the currently moving socket when commanded, and takes released masses away. It supplies no position readings. The target stays attached. Linear momentum conservation applies within each segment. Exchanges change the material system. This procedure cannot move the center of mass of an isolated, fixed collection of bodies.

## 1 · Matching the two load modes

Use [Wake's matched chains](../wake/THEORY.md) and [Prism's scale parameterization](../prism/THEORY.md). Let $\theta$ be target mass divided by total mass after pickup. Write $p$ for its home vector in the empty centered frame, $s=\theta p$, $f=p-s$, and $V=e^{i\phi}(1+b^\top q)$ for the measurable normalized coordinate. Empty acceleration and drive and yaw histories identify $b$ but can leave an interval of possible $\theta$.

Give each machine an extra load with the same center and a common intrinsic yaw inertia across paired worlds. Choose its mass so that the combined payload fraction is $k\theta$ for a common $k>1$ with $k\theta<1$. If the permanent target weighs $m$, this requires

$$
m_\mathrm{aux}/m=(k-1)/(1-k\theta).
$$

Hence **matching the dimensionless gain generally requires different kilograms**. Within a world the slugs are identical. The controller estimates $k$ from the ratio of the two fitted orbital increments. At the same point this ratio is independent of the chosen scale.

Changing from $\theta$ to $k\theta$ multiplies the target's three orbital increments by $k$. Adding the same central spin term in both matched worlds preserves their equal reduced mechanical laws. At a complete stop, attachment or release contributes no residual motion. Before each transfer require zero velocities, including free translation. Between switches coupled command histories then give identical normalized slides and yaw. No accelerometer is available after the original empty four seconds. Consequently neither the normalized histories nor their k-dependent increments need determine $\theta$. This ideal statement assumes matched spins and a common attainable excitation. The evaluator carries finite velocities through all changes and reports the resulting discrepancies. It never feeds back the silent partner.

## 2 · Exact cancellation

In ordinary segments cargo displacement is $f\Delta V$. Under extra mass it is $(f-(k-1)s)\Delta V$. Let $D$ be the final minus initial normalized coordinate, and let $W$ be the sum of the changes in that coordinate on the extra-mass segments alone. Telescoping gives

$$
X_\mathrm{end}-X_\mathrm{pickup}=fD-(k-1)sW.
$$

For physical goal $G$, solve the two complex equations at the two ends of the compatible family. With fixed mass $W=0$ the minimax miss for co-phased gains is $|G||f_1-f_2|/(|f_1|+|f_2|)$ by the triangle inequality. With switching, the two rows $[f_j,-(k-1)s_j]$ are independent when $p_j\ne0$, $\theta_1\ne\theta_2$ and $k\ne1$. Their determinant is $(k-1)p_1 p_2(\theta_1-\theta_2)$.

| Initial package | Invariant | $D$ | $W$ |
|---|---|---|---|
| Same end | $p$ | $G/p$ | $-G/((k-1)p)$ |
| Opposite end | $s$ | $0$ | $-G/((k-1)s)$ |

Substitution proves that these solutions hold at **every** feasible intermediate fraction. In particular at the opposite end the normalized coordinate comes back to its starting value while the cargo has moved the requested distance. The individual joints and heading need not trace closed paths. The controller solves the two-row system, without being told the real fraction. If the fit collapses to one model, other planning rules are appropriate. Ballast tests the unresolved chains.

## 3 · Splitting a large excursion

The combined-load stroke can initially carry the target away from its goal. Define $H=\max_j |(f_j-(k-1)s_j)W/G|$. The coefficient is real and nonpositive in the two cases above, and extrema over the interval occur at the endpoints. From progress $uG$, allocate an increment $d$ in progress. Execute $dW$ under extra mass and then $d(D-W)$ under normal mass. The new checkpoint is $(u+d)G$ for every body. For ideal straight segments choosing

$$
d=\min(1-u,(0.66+u)/H)
$$

keeps progress above $-0.66$ in units of goal length. This leaves nominal tracking room inside the 20 mm corridor. The code measures the accumulated loaded motion, corrects its next target, and returns to the common checkpoint. The final controller then restores heading and performs the signed turn with the normalized coordinate held fixed. Exact independent motion of $D,W$ and accurate segment tracking are assumptions in the construction. Joint limits, lag, velocity at a switch and estimation error can break it. There is no guarantee for arbitrary mechanisms.

## 4 · An explicit failure prediction

Hold the realized normalized strokes fixed and change the partner's true gain to $k'$. Then the extra endpoint miss has magnitude

$$
|k'-k|\,|s W|=\frac{|k'-k|}{k-1}|G|
\begin{cases}
\theta &\text{same end},\\
1 &\text{opposite end}.
\end{cases}
$$

This predicts asymmetry in sensitivity. Changing kilograms also changes the actual trajectories. The [post-hoc test](shift.py) integrates those trajectories and reports both ideal and measured errors. The separate [adaptation experiment](adapt.py) lets the receiving body sense its own reactions and recompute the tape. It relaxes the exchange budget, so it does not measure the isolated effect of feedback.

## Prior context

Controlling families with a common input is an established [ensemble control problem](https://arxiv.org/abs/0810.5116). Motion generated over cycles has an extensive [geometric mechanics literature](https://www.cds.caltech.edu/~murray/papers/1998_sdk98-phd.html). Here the specific calculation combines two mass modes on an indistinguishable mechanical family with a metric payload target. These results establish no historical priority, hardware performance or general solution to unknown-body control.
