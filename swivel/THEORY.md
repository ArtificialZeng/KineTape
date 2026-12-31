# From an unobservable selector to a task action

[Study](README.md) · [Policy](design.py) · [Six-world intervention](twins.py) · [中文](../docs/swivel.zh-CN.md)

## 1. An impossibility before contact

Consider the **same** carrier and $n$ concentric independent rotors. A selector $J$ chooses which surface can transmit force to a payload. Keep mass, geometry, gearing, friction parameters and measurement laws fixed. In our evaluator only collision eligibility changes. Until contact there are no forces depending on $J$, and the marker lies on the common axis.

Couple all worlds by the same initial state, controller randomness and measurement noise. Given equal histories, any causal controller takes the same action. The unloaded equations and output maps then give equal next states and readings. Induction gives identical empty histories, including stopping decisions. Under a uniform selector the probability of identifying it from **any** unloaded history is at most $1/n$. With nonuniform prior the bound becomes the largest prior mass. A port permutation or prior knowledge of rotor gains cannot remove this contact symmetry.

This argument applies to the contact selector. Other parts of the mechanism are learnable before loading. It would fail for a clutch with a measurable engagement transient or unequal unloaded inertia across selectors.

## 2. Why an ordinary load is informative

With level support and negligible motion, an eccentric load of mass $m$ at horizontal displacement $r$ produces an additional moment proportional to $mg(r_y,-r_x)$, up to the sign convention for the reaction. Under sticking contact its offset rotates in the carrier frame by the driven surface angle. In the ideal planar model with $r\ne0$ one can read the angle by

$$
y=\operatorname{atan2}(r_x r'_y-r_y r'_x,\ r^T r').
$$

This fails for a centered rotation-invariant payload under this observation rule. The real simulation keeps the arm moving, estimates horizontal moments through a fitted inverse dynamics model and uses smoothed joint histories. Tilt, sliding, estimation error and servo tracking all affect the reading. The controller deliberately uses no high-level rotor torque or direct observation of the box.

We now analyze **only** the scalar channel

$$
y_t=s g x_{t,J}+e_t,\quad |e_t|\le\epsilon,\quad s\in\{-1,+1\},\quad g\in[L,H].
$$

Here $x$ is the commanded vector relative to pickup. Angles do not wrap over the measurement range. Errors may be adversarial and need not be independent. The model is conditional. Four of the 91 adaptive estimates in the physical simulation violated its assumed envelope.

## 3. Sharp one-reading limit

To recover the signed index for every admissible gain with one scalar reading, sort $a_i=|x_i|$. Its positive possible observation bands are $[La_i-\epsilon,Ha_i+\epsilon]$ with mirrored negative bands. Exact distinction requires and suffices that

$$
La_1>\epsilon,\qquad La_{i+1}>Ha_i+2\epsilon.
$$

Necessity follows by sharing a point in overlapping closed intervals. Sufficiency follows by disjointness. The smallest possible maximum displacement is an **infimum** obtained by replacing both strict inequalities with equalities in that recursion. For $L=0.65,H=1.20,\epsilon=0.016$ the successive infima are approximately 0.0246, 0.0947, 0.2240 and 0.4628. A single command capped at 0.35 can distinguish at most three signed-index pairs, meaning three ports with both possible signs each.

For a unique signed port with remaining gain interval $[l,h]$, the command minimizing worst-case error against requested turn $\beta$ is $2s\beta/(l+h)$. Its exact worst-case error is $|\beta|(h-l)/(h+l)$ by balancing the two endpoint errors. For one reading at magnitude $a$, the largest possible ratio $(h-l)/(h+l)$ is attained at $l=L$, $h=\min(H,L+2\epsilon/a)$. Every compatible interval has width at most $2\epsilon/a$, and this interval itself is attained. For a tolerance $\tau$ tighter than the prior error, this gives the necessary and sufficient amplitude

$$
a\ge\frac{\epsilon}{L}\left(\frac{|\beta|}{\tau}-1\right).
$$

Thus a one-reading design must satisfy both this minimum for **every** port and the spacing recurrence. At the study's easiest turn of 0.38 rad and design tolerance 0.025 rad even the smallest amplitude must be at least 0.3495. Two distinct magnitudes with the necessary gap cannot fit under 0.35. This lower bound concerns the specified scalar channel and amplitude cap. A stream of other sensors could give a different answer.

## 4. Exact conditional motion design

First command the same positive displacement $a$ on all ports. The implementation scales the previous amplitude expression by using the midpoint gain as a planning estimate and caps it at 0.35. This is a heuristic, with a later correction available. In the experiment $La>\epsilon$, so the sign is determined by the first valid reading. The remaining magnitude interval $[l,h]$ is common to every port. The index is still completely undetermined in this scalar model.

Sort the next commands $z_1\le\ldots\le z_n$ and normalize the next observation by the known sign. Define $m(x)=\min(lx,hx)$ and $M(x)=\max(lx,hx)$. For a separation margin $G>2\epsilon$, the constraints

$$
m(z_{i+1})-M(z_i)\ge G
$$

give disjoint noisy bands. These are four linear inequalities per adjacent pair. Ignoring additional travel constraints, they can always be satisfied by increasing positive levels. Thus two scalar readings suffice for the signed index in this setting, although the gain may still need refinement. The simulator checks travel separately.

Choose a target endpoint $d=2s\beta/(l+h)$ and hold it fixed for planning. If index $j$ turns out to be active, the target rotor vector is $d e_j$ because all other rotors must park. Averaging over possible indices, minimize

$$
\|z-a\mathbf1\|^2+\frac1n\sum_j\|z-d e_j\|^2
=2\|z-c\mathbf1\|^2+\mathrm{constant},\qquad c=(a+d/n)/2.
$$

The uniform average is a design choice. It is consistent with the common first displacement and an index-independent scalar noise law. The optimum is unique after sorting. Every adjacent gap is tight. If a gap has slack and $z_i<c$, increase $z_i$ slightly, relaxing the constraint with its left neighbor. Otherwise decrease $z_{i+1}>c$ slightly, relaxing the constraint to its right. Either case contradicts optimality.

For each possible count of negative levels the two piecewise linear slopes are now fixed. Every tight gap has the form $m_{i+1}z_{i+1}=M_i z_i+G$ using the relevant slopes. Thus $z=u z_1+v$ with positive $u$. Sign consistency gives an interval for $z_1$. Project $u^T(c\mathbf1-v)/(u^Tu)$ onto it. Keep the best of at most $n+1$ candidates. This is the implementation in [design.py](design.py), using $O(n^2)$ arithmetic and $O(n)$ working space.

**Fixed control.** Before observing the sign the two nominal endpoints cancel in the uniform sign average, so $c=a/2$. All possible first-read intervals have width at most $w=\min(H-L,2\epsilon/a)$. For sorted neighboring levels on the same side of zero, the worst predicted gap over these intervals occurs at $[L,L+w]$ by direct substitution. For opposite signs only the lower endpoint matters. This widest low interval is attainable. Hence solving once at $[L,L+w]$ gives the robust fixed design for this common first motion and objective.

This derivation concerns the nominal two increments after the first motion, with identity-averaged terminal costs. The realized controller re-estimates the gain after the second observation, may measure again during the actual turn, and can fail. No result here guarantees lower electrical energy, globally minimal motion over arbitrary policies, success on hardware or even a valid angular error envelope.
