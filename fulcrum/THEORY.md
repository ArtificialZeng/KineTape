# Observing a transmission under gravity

## What the observation can reveal

Use port displacements $q$ in the controller's coordinate system, with power $u^\top\dot q$. In the modeled coaxial forest the surface yaw relative to its flange is $\phi=a^\top q$ up to an arbitrary origin. Every shaft on the output path contributes its signed gear ratio. The other coefficients vanish. This follows by composing rotations about the same axis.

Let $R$ take flange coordinates to world coordinates, $h=R^\top e_z$ point up in flange coordinates, $r=(r_x,r_y)$ be the horizontal offset of the load center of mass and $m$ its mass. At rest with sticking contact, differentiating potential energy with respect to $\phi$ gives the holding moment

$$S=mg(r_x h_y-r_y h_x).$$

The height cancels because the derivative of a rotation about $e_z$ is orthogonal to $e_z$. Virtual work for arbitrary $\delta q$ requires $u^\top\delta q=S a^\top\delta q$. Axis-centered rotor masses contribute no static gravity torque about their axes. With constant additive offsets $b$, two static readings at equal shaft angles satisfy

$$u_1-u_0=(S_1-S_0)a.$$

**One nonzero moment difference determines every coefficient simultaneously** in this ideal model. A single absolute reading with arbitrary $b$ allows every $a$ by choosing $b=u_0-S_0 a$. A centered load, or any pose pair with unchanged moment, leaves all $a$ indistinguishable through this channel. If the lever scale is unknown, the product alone has a multiplicative ambiguity. The experiment estimates mass and offset independently from the carrier. No direct yaw measurement is needed.

The earlier [scalar channel](../swivel/THEORY.md) observes cargo rotation after applying shaft motions. Here a **vector** of holding efforts is observed and the carrier changes inclination. The information available is different.

At fixed $\|\Delta h_{xy}\|=H$, Cauchy–Schwarz gives $|\Delta S|\le mg\|r\|H$, attained parallel or antiparallel to $(-r_y,r_x)$. If $r$ lies in a disk of radius $\rho$ around $\hat r$, the least possible absolute projection along unit direction $v$ equals $\max(0,|(-\hat r_y,\hat r_x)^\top v|-\rho)$. Thus the same direction maximizes the worst-case signal. The policy targets this direction relative to nominal level, subject to reach limits. Its scale estimate uses the fitted poses actually reached.

**Identifiability stops at the effective transmission.** Two coaxial paths with the same signed coefficients in different ancestor orders produce identical static differences and identical output turns for all displacements. Neither this experiment nor this argument determines the hidden shaft order. Inertial transients could carry additional information. If a measured coefficient differs between two models, commanding only its coordinate distinguishes their ideal predicted turns. Consequently $a$ is a complete description of the ideal relative-turn map.

## When one reading is sufficient for the requested angle

Orient the difference so the estimated scalar $s$ is positive. Assume $y=S a+e$, $S\in[s(1-\zeta),s(1+\zeta)]$, $|e_j|\le\eta$. These are bounds on a **differenced, windowed** model. They include errors in moment prediction, settling and the motor sensors. The [evaluation](scores.json) checks the existence of a common scale across all true coordinates. Bounds in this section are conditional, with no coverage guarantee.

For $c_j=|y_j|$, zero is feasible on a coordinate if $c_j\le\eta$. Activity of magnitude at least $g_0$ is individually possible if $c_j+\eta\ge g_0s(1-\zeta)$. Require exactly one alternative per coordinate and some activity. The sign is then fixed on each active coordinate. This is conservative because these checks ignore cross-coordinate restrictions. After screening, set inactive coordinates to zero and relax the gain floor. The following optimum is exact for this larger uncertainty set, before checking travel and motion feasibility.

Let $\beta>0$ be the magnitude of the requested turn. Consider a unit direction $p\ge0$ on the active ports and assign command signs to agree with the estimated transmission and target. Reversing any opposing component increases nominal progress at the same uncertainty width. Put $A=c^\top p$, $B=\eta\|p\|_1$. For amplitude $k\ge0$ and $A>B$, the attainable target-oriented turn spans

$$\left[k\frac{A-B}{s(1+\zeta)},\,k\frac{A+B}{s(1-\zeta)}\right].$$

Both ends are attained by taking all errors to the corresponding corners and selecting one common extreme scale. Centering this interval on $\beta$ minimizes absolute worst-case error. The unique amplitude and radius are

$$k=\frac{\beta s(1-\zeta^2)}{A+\zeta B},\qquad R=\beta\frac{\zeta A+B}{A+\zeta B}.$$

For $\zeta<\delta/\beta<1$, the condition $R\le\delta$ is equivalent to $B\le\lambda A$ with

$$\lambda=\frac{\delta/\beta-\zeta}{1-\zeta\delta/\beta}.$$

Since $A/\|p\|_1$ is a weighted mean of the $c_j$, **some direction suffices exactly when** $\max_j c_j\ge\eta/\lambda$. The best possible radius follows by substituting $B/A=\eta/\max c_j$. More active shafts do not improve this worst-case radius under simultaneous adverse errors. They can spread a turn over several drives.

## Choosing among sufficient directions

Maximize nominal response $c^\top p$ subject to $p\ge0$, $\|p\|_2\le1$ and $v^\top p\ge0$ for $v=\lambda c-\eta\mathbf 1$. Ignore screened-out ports. If $p=c/\|c\|_2$ works it is optimal. If the largest $v_j$ is zero, only tied maxima can be used, with equal weights optimal. Otherwise for $\mu\ge0$,

$$c^\top p\le(c+\mu v)^\top p\le\|[c+\mu v]_+\|_2.$$

Equality holds at the normalized positive part when the constraint is tight. This vector is proportional to $[c-t]_+$ with $t=\mu\eta/(1+\mu\lambda)$. Increasing $t$ raises the weighted mean of surviving $c_j$ because it suppresses smaller coordinates proportionately more. The mean is continuous before the largest value. Bisection therefore finds a tight feasible threshold when needed. The implementation uses 55 iterations and explicitly checks the final travel bound. This maximizes nominal effect per unit Euclidean displacement among sufficient directions. It makes no energy optimality claim.

## From static equations to the simulation

The servo stays active. Weighted readings use 420 samples, and the controller evaluates orientation at the weighted mean carrier configuration. Residual motion, application of effort one tick before the observation, carrier error, compliance and sliding can all violate the equations. The initial zero and loaded readings also affect the lever estimate. The reported radius covers ideal commanded relative turn under the model. Tracking and contact require separate physical scoring.

The virtual-work relation is standard [open-chain statics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-2-statics-of-open-chains/). Gravity-based identification and [torque-sensor calibration](https://users.cs.utah.edu/~jmh/Papers/Ma_ICRA96.pdf#page=1) also have a long history. The experiment combines a contact-dependent unknown transmission, a task-selected inclination, multiple simultaneous drive observations and an explicit decision about which motion the data support. It establishes no priority claim.
