# A working path from an unseen pivot

## What can be identified before the first turn?

Let a carrier end in a forest of balanced rotors with coincident centers, each with unknown positive scalar inertia $I_v$ times the identity. The axes through their shared point may differ arbitrarily. At neutral let $w_i$ denote the signed angular velocity per unit motor rate, in the flange frame, with the gain included. Let $D_i$ be the sum of the scalar inertias of rotor $i$ and all descendants. No attachment or gear labels are given.

**Empty motion.** In the ideal locked configuration each body's angular acceleration is the flange acceleration $\alpha$. Its torque at the center is $I_v\alpha$ since the isotropic gyroscopic term vanishes. Translation and gravity exert no moment about the common pivot. Virtual work on port $i$ gives

$$u_i=c_i^\top\alpha+b_i,\qquad c_i=D_iw_i.$$

This needs three independent acceleration directions after removing the constant intercept $b_i$. In the simulation the shafts are servo-held. We regress on windowed increments of body-frame angular velocity and add own-port acceleration and velocity as nuisance regressors. Cross-axis compliance, residual wrist motion and carrier error make this an approximate model. A measured center point alone is insensitive to all shaft rotations.

**Loaded rest.** Write $h$ for vertical in flange coordinates, $r$ for the eccentric load center and $t=mg(r\times h)$. Difference the holding efforts against the empty baseline. With one sticking surface and the same configuration, the result is $y_i=w_i^\top t$ on the active path and zero elsewhere. Thus for any contact wrench with $c_i^\top t\ne0$ on each candidate,

$$\text{active}\iff y_i\ne0,\qquad D_i=\frac{c_i^\top t}{y_i},\qquad w_i=\frac{c_i}{D_i}\quad\text{on that path}.$$

Positive inertias imply strictly decreasing $D_i$ from the flange to the contact. Sorting identifies the order even for nonparallel axes. A common positive scale error in the wrench preserves the order but changes the angular calibration. A level reading needs only the horizontal lever. A shaft parallel to $r$ is invisible to every static gravity direction with the same lever. For the other shafts the uninformative vertical directions lie on a finite union of great circles. This is an exact statement about noiseless signals with known moments. It does not imply good conditioning.

**In the experiment** the carrier estimates the mass and horizontal offset by weighing. The height is unknown. A regularized nonlinear fit uses several gravity projections when necessary. The design mean gain is 0.91 along the measured direction with scale 0.22. Transverse scale is 0.0042. The prior height is 15 mm with a 10 mm scale, the horizontal scale 0.35 mm and the effort scale 0.00032. An absolute differenced effort above 0.0009 on any reading marks a port active. Silent ports with weak predicted projections can require more motion. A predicted information update ranks 64 possible tilts, emphasizing commanded and potentially hidden ports. These are engineering choices. The observations are neither independent nor known to follow this assumed noise model.

## When does uncertain order matter?

For ordered active list $\pi$, the neutral-to-command rotation is the [standard product of exponentials](https://modernrobotics.northwestern.edu/nu-gm-book-resource/4-1-1-product-of-exponentials-formula-in-the-space-frame/)

$$F_\pi(q)=\prod_{j=1}^m\exp([w_{\pi_j}q_{\pi_j}]_\times).$$

Here $[v]_\times x=v\times x$. The local spatial Jacobian rotates each axis by its predecessors. We solve with truncated pseudoinverse updates on the rotation group. One linear update would depend only on the unordered columns. Swapping two nonparallel axes changes a second-order term proportional to their cross product. The robot sends a coordinated simultaneous ramp. The order in this expression is **mechanical ancestry**, not a schedule for moving motors one by one.

Let $d$ be shortest rotation angle. Use candidate orders $\mathcal P$ and scales $s_i$. If the true active set is correct, its order is in $\mathcal P$, and $\sum_i\|\Delta w_i\|^2/s_i^2\le4$, then for target $T$ the ideal terminal error satisfies

$$d(T,F_{\rm true}(q))\le\max_{\pi\in\mathcal P}d(T,\widehat F_\pi(q))+2\sqrt{\sum_i q_i^2 s_i^2}.$$

Indeed changing one axis changes its exponential by at most $|q_i|\|\Delta w_i\|$ in angular distance. Integrate the differential along the straight segment in rotation-vector space, whose exponential has differential norm at most one in the rotation metric. Use left and right invariance, telescope the product, and apply Cauchy–Schwarz. This allows multiple orders if they all produce a suitable action.

The controller estimates $s_i$ by combining local linearized gain uncertainty with a fixed transverse scale in quadrature. It keeps orders consistent with intervals around $D_i$ built from the same gain estimates and an additional relative allowance of 0.018. It approves at a bound of 0.026 rad or less subject to drive, activity and travel checks. This theorem is **conditional**. Only a separate comparison to simulator truth tests whether the true model was inside those assumptions. Servo tracking, load slip and the difference between neutral and actual pickup state also require separate checks. No probability of coverage is asserted.

## A lower bound for commands that must tolerate every order

This analysis was added after the first study. It tests a stronger requirement than average performance. Give a planner every true signed axis and the active set, but require **one** displacement vector $|q_i|\le1$ to achieve angular error at most $\delta$ for every permutation. Let $T$ have axis $z$ and angle $0<\beta<\pi/2$. Write $n_i=w_i/\|w_i\|$, $\theta_i=|q_i|\|w_i\|<\pi$ and $b_i=\sin(\beta/2)\|n_i\times z\|$.

Place drive $i$ first, writing the product as $P=R_i B$. Moving it to the end yields $R_i^{-1}P R_i$. If both products reach the same target within $\delta$, invariance and the triangle inequality give $d(T,R_i^{-1}TR_i)\le2\delta$. The two target quaternions have inner product $1-2b_i^2\sin^2(\theta_i/2)>0$ by the angle restriction. Hence

$$4\arcsin(b_i\sin(\theta_i/2))\le2\delta.$$

For $b_i>0$, set $a_i=\min(\|w_i\|,2\arcsin(\min(1,\sin(\delta/2)/b_i)))$. For $b_i=0$ use $\|w_i\|$. Necessarily $\theta_i\le a_i$. Two families of necessary conditions follow.

* The total available angle must cover the task, $\beta\le\delta+\sum_i a_i$.
* Retaining only factor $i$ moves a product by at most $\sum_{j\ne i}a_j$. The closest rotation about $n_i$ to $T$ is at distance $2\arcsin(b_i)$, by projecting its quaternion onto the span of the scalar unit and $n_i$. Thus $2\arcsin(b_i)\le\delta+\sum_{j\ne i}a_j$ for each $i$.

All right sides are nondecreasing for $0\le\delta\le\beta$. [The calculation](bound.py) bisects a violated condition with a small numerical margin. It uses true axes and ordinary floating point. It is separate from action selection. A lower bound above 0.030 rad rules out a universally valid displacement at that tolerance for that unordered set. Failure to rule it out gives no feasible command. Some orders may be physically implausible under a more informative prior. This calculation says nothing about planners with order evidence, intermediate feedback or the probability of success on a random order.

## Letting the wrist calibrate the carrier

The follow-up refines the point-based carrier by requiring its predicted angular acceleration to explain the effort histories of the invisible shafts. For each candidate carrier geometry build a matrix $A$ of windowed angular accelerations, an intercept and the shaft's own acceleration and velocity. Write $y$ for the windowed measured effort. The best coefficients are $v=A^+ y$. Add $r=Av-y$ to the visual residual, projecting out the unknown coefficients at every iteration. For constant full column rank, differentiating the normal equations gives

$$dr=(I-AA^+)(dA)v-(A^+)^\top(dA)^\top r.$$

The discrete rotation increment uses the first terms of the inverse left Jacobian near zero. Compare [implementation](calibration.py) and [paired protocol](followup.md). This uses the same recorded streams. Rank deficiency, anisotropic rotors, noncollocated centers or a poor carrier fit can invalidate the method.
