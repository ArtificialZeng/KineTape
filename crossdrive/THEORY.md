# When can simultaneous motion reveal the final drive?

The following results distinguish instantaneous information, information along a motion, and a task-level impossibility. They concern ideal observations unless otherwise stated. The [controller](graph.py) estimates the inputs from noisy servo records. Its decisions can fail.

## The coupling observation

Work in motor coordinates $x$ and effective rigid joint coordinates $s_i=f_i(x_i)$. Assume independent monotone transmissions, $d_i=f'_i>0$, and a common physical reference where $s$ is known. The rigid kinetic energy has matrix $M(s)$ after projecting onto the carrying coordinates. The transformed inertia is

$$H=A+D M(s)D,\qquad D=\operatorname{diag}(d_1,\ldots,d_n).$$

This follows by substitution of $\dot s=D\dot x$. An unknown additive diagonal $A$ covers motor inertia or an implicit diagonal velocity term. Both inertias must have the same effort normalization. Side coordinates are fixed or known inputs of $M$. See [Tare](../tare/TWO.md) on scale and [Keel](../keel/THEORY.md) on estimating a finite configuration model. The code stores the home diagonal including unknown rotor terms. It uses that diagonal only for weights and a separate ablation.

For any nonzero cross term, $H_{ij}/M_{ij}(s)=d_i d_j$. With log ratios $u_i=\log d_i$, this becomes $u_i+u_j=b_{ij}$. A known ratio is an anchor $u_i=b_i$. Stack these rows into $B$, with a **plus** at both ends of an edge.

**Instantaneous uniqueness given the pose.** The log ratios are unique iff every connected component contains an anchor or an odd cycle. Every unanchored bipartite component contributes one degree of freedom, including a single isolated vertex.

*Proof.* Along an edge a kernel vector alternates sign. A fixed vertex forces zero throughout its component. An odd cycle forces a value to equal its negative. In the remaining components the two colors can take arbitrary opposite constants, which describes the entire kernel. For example, on a triangle $d_1=\sqrt{(d_1d_2)(d_1d_3)/(d_2d_3)}$. Positive weights preserve rank. Weak edges can make this inversion arbitrarily unstable. ∎

In particular, an unanchored connected tree always lacks one scalar. One additional edge between same-color vertices suffices. A dense bipartite graph still lacks it. This algebra is established in sparse rank-one completion, including [Ma et al., ICML 2018](https://proceedings.mlr.press/v80/ma18b.html). Simultaneous calibration and latent joint estimation have a long history, for instance [Wu et al., STAC](https://www.roboti.us/lab/papers/WuHumanoids13.pdf). Our question is how to use these products when the configuration entering the denominator is itself missing, then decide and deliver in that same transfer.

## Recovering the pose needed to measure the pose

**Path result.** Suppose $x(t)$ is absolutely continuous with finite travel and the true initial $s(0)$ is known. Split time into finitely many intervals. On each, select a known set of edges and anchors such that $B$ has full column rank. Assume the true trajectory stays in a tube on which the selected rigid cross terms are nonzero and $\log|M_{ij}(s,t)|$ is uniformly Lipschitz in $s$. Explicit time can encode known side motion. Let $P(t)$ be any bounded measurable left inverse of $B$ independent of the candidate state. For an unknown state $z$ form

$$b_{ij}(z,t)=\log|H_{ij}(t)|-\log|M_{ij}(z,t)|,$$

and use known log ratios on anchor rows. For $0<d_-\le d_i\le d_+$ let $F$ clip componentwise to $[\log d_-,\log d_+]$ and then exponentiate. Then the on-path effective joint coordinates are the unique solution from $z(0)=s(0)$ of

$$\dot z=\operatorname{diag}(\dot x)\,F(P(t)b(z,t)).$$

The actual pose need never be supplied after initialization. All drives, including the last, may be moving outside the known reference interval.

*Proof and sensitivity.* The true $s$ solves the equation since $Pb(s,t)=u(t)$. In the infinity norm let $\|P\|\le\alpha$, the log-coupling Lipschitz constant be $L$, and errors on the right-hand observations and log model together be bounded by $\eta$ per row throughout the tube. Clipped exponentiation is $d_+$-Lipschitz. With $V(t)=\int_0^t\|\dot x\|_\infty\,dt$, comparison of integral equations yields

$$E(t)\le E(0)+d_+\alpha\int_0^t (\eta+LE)\,dV,\qquad E=\|z-s\|_\infty.$$

For $L>0$, Grönwall gives

$$E(t)\le E(0)e^{cV}+(\eta/L)(e^{cV}-1),\qquad c=d_+\alpha L.$$

For $L=0$ the additive term becomes $d_+\alpha\eta V$. The bound holds until exit from the assumed tube. With zero errors it gives uniqueness and prevents that exit. Continuity joins the intervals. ∎

This suffices for recovery along the observed path. Full rank at every time is not necessary, for example when an ambiguous component is stationary. Repeated visits or additional force channels can also supply information. This result says nothing about unvisited transmission functions.

**A genuine path ambiguity.** Take two motors with constant rigid cross-inertia, both moving monotonically together beyond their reference interval. Compare two unit ratios with $d_1(x)=e^{h(x)}$ and $d_2(x)=e^{-h(x)}$, where $h$ is a smooth nonnegative bump supported outside the reference interval. Integrating from the same reference gives different physical positions but exactly the same cross measurement for the whole path. Small bumps respect any strict ratio and slope slack. This example is for off-diagonal observations alone. Self terms and other dynamics can differ.

## A task that cannot use the same terminal command

For the first cohort, three spins or helices give $R=R_a(\alpha)R_b(\beta)R_c(\gamma)$. Slides do not rotate. Use unit vectors $a,b$ and include the actual angular scale in $R_c(z)=\exp([w_c]_\times z)$. The third spin is the terminal drive. For every choice of the earlier joints,

$$\angle(a,R R_c(-\gamma)b)=\angle(a,b).$$

The last rotation cancels, the second fixes $b$, and the first preserves polar angle to $a$. Replacing the achieved $R$ by the requested $R_*$ can change that angle by at most the rotation error. Thus a lower bound for twin $k$ at terminal motor value $x$ is

$$g_k(x)=|\angle(a,R_* R_c(-f_{c,k}(x))b)-\angle(a,b)|.$$

It is $K=d_+\|w_c\|$-Lipschitz, including near the poles by the spherical triangle inequality. For a shared nominal final motor vector sampled against a uniform grid of spacing $h$ in $[-0.5,0.5]$, allow each twin its own terminal tracking error up to $\rho$. The worse orientation error is at least

$$\min_{x\ \mathrm{on\ grid}}\max_k g_k(x)-K(h/2+\rho).$$

The two earlier rotations may even differ arbitrarily between twins. We use 8192 intervals, $\rho=0.0004$ and subtract another $10^{-11}$ radians numerically. The analytic inequality is exact. The numerical evaluations use floating point, without interval arithmetic. Values over 0.5° exclude any common nominal terminal coordinate under the test limits. Values below the threshold are inconclusive. This does not exclude a common feedback law that reacts differently to new observations.

## Where the implementation departs from the theorem

The regression uses finite windows, fits acceleration and its linear change with time, symmetrizes, and subtracts only a first-order side-motion correction. It evaluates coupling at a predicted configuration. Sign-inconsistent and weak edges are dropped. Weights and edge sets are recomputed from estimates. Each drive integrates outward knots by trapezoids and uses the [scalar remaining-distance rule](../odometer/THEORY.md). A parked drive may still be measured. The robot estimates geometry, uses heuristic thresholds, and may have already passed a window center when deciding. There is no validated uniform log-error bound, exact switch schedule, joint pose-error certificate, collision check or real-time compute guarantee.
