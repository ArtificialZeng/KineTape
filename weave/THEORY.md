# What can a grip make observable?

Weave uses a zero-momentum free flyer with revolute joints. A single sensor on the free base measures attitude and biased acceleration. Encoders measure joint coordinates. The two linear identities below concern **translation of the system center**. They make no assumption about how the free base rotates. Stronger sensors, angular dynamics, known fixture geometry or known mass can change the identifiability question.

## Recovering a tree from mixed derivatives

Let $q=0$ be home. Use $w_i$ for the unit signed axis in home coordinates. Define $h_i=w_i\times r_i$, where $r_i$ is the first moment of the downstream subtree about the hinge divided by total empty mass. With $B_i(t)=\exp(t[w_i]_\times)$ and $A_i$ the ordered product of strict ancestor rotations, define

$$D_i(q)=A_i(q)[\sin(q_i)I+(1-\cos q_i)[w_i]_\times].$$

The center increment of the empty body in base coordinates is $\Delta c(q)=\sum_i D_i h_i$. This follows by turning the hinges in root-to-leaf order. At each turn the downstream assembly still has its home shape and all earlier translations cancel in its displacement.

At home, the first derivative is $h_i$ and the pure second derivative is $k_i=w_i\times h_i$. Thus $w_i=(h_i\times k_i)/\|h_i\|^2$ for nonzero $h_i$. For $i\ne j$, the mixed derivative equals

- $w_i\times h_j$ if $i$ is a strict ancestor of $j$,
- $w_j\times h_i$ if $j$ is a strict ancestor of $i$,
- zero for unrelated branches.

Only the first of these cases differentiates a rotation in $A_j$. The reverse case differentiates $A_i$. All other terms vanish at home. If all three candidate vectors for each pair are distinct and these derivatives are available exactly, this recovers the entire ancestor relation. Its transitive reduction gives the parents. Parallel, balanced or symmetric configurations may violate these hypotheses. The pairwise decision needs quadratic many comparisons. Recovering the derivatives and checking parent consistency incur additional cost.

### Fitting while moving

Let $R$ rotate base coordinates into the initial axes, $d$ be displacement of the sensor origin and $c$ its empty center offset at home. Linear momentum balance gives $d+(R-I)c+R\Delta c=0$. Estimate the centers and derivatives jointly, using the basis $1,\sin q_i,1-\cos q_i,\sin q_i\sin q_j$ and a symmetric temporal second difference at a lag of 23 ticks. This attenuates slow integration error. Finite mixed motions have higher terms. A single noisy trajectory need not recover the Taylor coefficients.

The implementation orders local edits of the pair labels and refines at most five consistent trees with full rotations. For the subtree increment $b_i=u_i+B_i v_i$ with $v_i$ the sum of child increments, a left perturbation of both its home axis and its local moment gives the Jacobian $B_i[v_i]_\times-[b_i]_\times$. Transform by ancestors and the base. A separate scalar rescales $u_i$. The rotated center's derivative with respect to $c$ is $R$. Differencing removes the constant home reference. This avoids exhaustive evaluation of every labeled tree. The linearization, stopping thresholds and local edits have no global convergence guarantee.

## One moving payload at an unknown mount

After pickup let $a=M/(M+m)$, $\theta=1-a$, $p$ the load center at home, and $C=ac+\theta p$. A candidate mount has path $P$ and rotation $S$ relative to the base. Its unknown rigid displacement is $\sum_{i\in P}D_i b_i$ with each $b_i$ transverse to $w_i$. Also allow a translation $\lambda(t)$ on an unknown unit line $u$ fixed in mount axes. The test uses a spring with an unannounced change of equilibrium. No spring law enters the fit.

$$-d=(R-I)C+aR\Delta c + R\sum_{i\in P}D_i\beta_i+RSu f(t),$$

where $\beta_i=\theta b_i$ and $f(t)=\theta\lambda(t)$. The coefficients other than $u,f$ are linear when using two transverse coordinates per $\beta_i$.

**Eliminating unknown slip.** Rotate the equation into mount axes by $(RS)^\top$ **before** differencing in time. For the correct mount this gives a vector-valued regression $Y=Gx+fu^\top$ in stacked sample notation, absorbing the temporal filter into $G,Y,f$. The slip direction is constant even while the base and holder rotate. Let $Z$ contain the scalar time histories of every component of every regressor. Then

$$(I-ZZ^\dagger)Y=[(I-ZZ^\dagger)f]u^\top.$$

If the remaining slip history is nonzero, this matrix has rank one and its leading right singular vector gives the line up to sign. This is an exact conditional statement for a correct body and path. Motion confined to the feature span, very small slip or an incorrect path defeats this argument. The numerical algorithm uses this estimate to initialize a joint tangent refinement. For nearly fixed loads the line need not be meaningful. A small residual alone does not identify the grip.

## Why a terminal grip can hide mass

After projecting onto the two-dimensional complement of $u$, denote the mass column by $v$ and all remaining linear columns by $N$. For a fixed path and line in this unconstrained regression, $a$ is unique exactly when $v$ lies outside the column space of $N$. If it does not, a change in $a$ can be canceled by changes of the other coefficients. The code reports the norm of the orthogonal remainder divided by the square root of the number of filtered samples. A finite nonzero value does not guarantee accuracy.

**Serial tip obstruction.** When every port lies on $P$, $R\Delta c=\sum_{i\in P}RD_i h_i$. For any sufficiently small scalar $\epsilon$, replace $a$ by $a+\epsilon$ and each $\beta_i$ by $\beta_i-\epsilon h_i$. Leave $C$ and $f$ unchanged. The same observations solve the center equation for every motion, before or after projection. With unknown $p$, the new $C$ decomposition is equally admissible in the regression. The data need not determine mass fraction even with infinitely many samples.

**One joint inward.** After removing a hinge $j$ from the carrying path, the only new mass information is the remainder of $RD_j h_j$ outside the new nuisance span, after mount transformation, filtering and projection. A nonzero remainder restores uniqueness conditional on the path and line. Its magnitude can be arbitrarily small. Freeing a balanced or unexcited hinge can yield nothing. This explains why the one-inward test has both successes and failures.

The ambiguity concerns a relaxed translational model with unknown lever arms and free slip histories. It is not a construction of dynamically identical complete robots. The selector substitutes measured empty motion for unknown future motion and scores the weakest of three coordinate projection choices. The comparison with the actual nearest-base site is essential. In this study both chose the same site whenever a choice was made.

## Feedback and limits

Once the fraction is available, cargo displacement in initial axes is

$$z=\frac{a}{1-a}\left(c-d-R(c+\Delta c(q))\right).$$

This holds during internal relative motion. The feedback controller starts with an empirical angular response, projects the hidden relative displacement onto the estimated slider, uses local differentiation and bounded least squares, and updates its angular map from measured changes. It can stall or misjudge arrival. World translation uses interval acceleration rotated into the start frame, integration and approximate stationary boundaries. The optional reserve uses independent acceleration noise at constant orientation. Its false stops and loss of coverage are reported.

## Related directions

[Haviland and Corke](https://arxiv.org/abs/2010.08696) describe Jacobian and Hessian calculations from specified kinematics. [Proprioceptive information graphs](https://pubmed.ncbi.nlm.nih.gov/38091427/) address body-structure inference. [Space robot momentum identification](https://arxiv.org/abs/1809.00367) studies minimal parameters and excitation. [Recoil](../recoil/THEORY.md) uses matched poses and two attachments. The question here is whether mixed center derivatives, moving-frame slip elimination and a physical change of grip together allow identification during a single pickup. The comparisons are contextual and do not establish priority.
