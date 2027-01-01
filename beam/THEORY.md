# A delivery trajectory whose stopping event identifies the missing scale

[Study](README.md) · [Path solver](plan.py) · [Exposure planner](gate.py) · [Checks](../tests/test_beam.py)

## 1. The mechanical ambiguity

Take the matched free planar chains in [Sounding](../sounding/THEORY.md) and the sensor-rooted inverse of [Cove](../cove/THEORY.md). Every slide is on the path from the load to a co-oriented inertial package. Within an indistinguishable family the cargo displacement and sensor-to-latch vector are

$$
X-X_c=h(Q-Q_c),\qquad Q=e^{i\phi}U,\qquad
U=\delta(1+b^\top q),\qquad V=c_++w_+^\top q,\qquad
D_{\rm local}=hU-V.
$$

Here $q$ is the vector of normalized slide positions, $\phi$ is world heading, subscript $c$ denotes capture, and $h=M/m$ is unloaded mass divided by cargo mass. The common coefficients are taken as exact for this derivation. The package and latch are points. The center of mass is stationary. Without a separating observation, the same action history produces a shared normalized endpoint $z$ and displacements $hz$. For a desired displacement $G$ of length $d$, a remaining interval $[a,u]$ has exact relaxed minimax miss

$$
E(a,u)=d\frac{u-a}{u+a},\qquad z^*=\frac{2G}{a+u}.
$$

Indeed multiplying the two endpoint errors by the opposite ratios and subtracting gives the lower bound by the triangle inequality. The displayed command attains it for both endpoints and convexity covers the interior. This assumes freedom to command any normalized endpoint. For $[1.4,6.5]$ and $d=20$ mm the prior risk is 12.91 mm.

## 2. Arrange for an event at delivery

Select a unit complex normal $\nu$ once, in the sensor's body axes. A gated switch reports the sign of

$$
s=\operatorname{Re}(\bar\nu(hU-V))+\epsilon.
$$

An interrogation costs one sign, whether it returns positive or negative. The first positive ends access. Skipped ticks return nothing. This interface can reveal more than one bit through the sequence of outcomes. It requires a cooperative latch marker or equivalent idealized sign channel. No distance, bearing magnitude or world translation is exposed.

Let $T$ decrease continuously from $H$ to $\ell$ over the scan. Prescribe two simultaneous constraints

$$
Q=Q_c+G/T,\qquad \operatorname{Re}(\bar\nu V)=T\operatorname{Re}(\bar\nu U).
$$

**Arrival identity.** Suppose the path is physically realized and $\gamma=\operatorname{Re}(\bar\nu U)>0$ throughout. In the limit of continuous monitoring and zero error,

$$
s=\gamma(h-T),\qquad X-X_c=(h/T)G.
$$

For every $h\in[\ell,H]$ the first nonnegative sign occurs at $T=h$ and hence at $X-X_c=G$. Each earlier scan point is on the route from pickup to the target. The time is an observation about the particular body. If $h=H$ the first active point already fires. The approach before that point, motor dynamics, finite sampling, imperfect identification, heading recovery and final turn are outside this identity. The experiment charges all of them.

At a discrete query with the ideal geometry the signed along-track overshoot is $d(h/T-1)$. Thus gaps in the threshold sequence control spatial error directly. This statement does not guarantee an exact arrival when a command is delayed or a sample is skipped.

## 3. Realize the three constraints with internal motors

Stack $\operatorname{Re} b^\top,\operatorname{Im} b^\top,\operatorname{Re}(\bar\nu w_+^\top)$ into $A$. Suppose $A$ has row rank three. Take a right inverse $P$ and choose $y(t)$ in its null space. For complex world paths $C,F$ define

$$
q=y+P\begin{bmatrix}
\operatorname{Re}(e^{-i\phi}C/\delta-1)\\
\operatorname{Im}(e^{-i\phi}C/\delta-1)\\
\operatorname{Re}(\bar\nu(e^{-i\phi}F-c_+))
\end{bmatrix}.
$$

Set $C=Q_c+G/T$ and $F=TQ_c+G$. Then $F=TC$ and substitution gives both scan constraints. To approach the scan, interpolate from the current world vectors of package and normalized cargo to the initial conditions at $T=H$. Fade the initial null component smoothly.

The free base obeys $I(q)\dot\phi+B(q)^\top\dot q=0$. Writing $v=\partial_\phi q$ and $a=\partial_t q$ at fixed heading gives the scalar initial-value problem

$$
\dot\phi=-\frac{B^\top a}{I+B^\top v}.
$$

Away from a zero denominator this gives a local motion lift. The numerical solver iterates midpoint headings, rejects singular or over-travel paths, searches 48 normals and trades positive slope against peak slide travel. It uses lag compensation. Local solvability does not ensure a feasible sweep for every body.

## 4. How many signs are necessary?

Use a bounded additive comparator error $|\epsilon|\le\eta$ and exact pose. At query $j$ write $T_j=\operatorname{Re}(\bar\nu V_j)/\gamma_j$, with positive gain $\gamma_j$. The half-width in ratio units is $e_j=\eta/\gamma_j$. A positive permits $h\ge L_j=T_j-e_j$. A negative permits $h\le U_j=T_j+e_j$. Endpoints use the closure of the possible ratios. Assume errors can vary adversarially between queries. For a spatial tolerance $0<\tau<d$, let $r=(d+\tau)/(d-\tau)$. A remaining interval is sufficient for an unconstrained terminal command exactly when its upper-to-lower ratio is at most $r$.

### Constant uncertainty and freely chosen thresholds

Before the first positive the surviving set is $[\ell,u]$. While $u>r\ell$, a positive must leave a sufficient interval since sensing then terminates. Any informative query therefore has $T-e\ge u/r$. The smallest possible new upper bound after a negative is $u/r+2e$, attained with $T=u/r+e$. The bound is monotone in $u$, so choosing it at every step minimizes the worst-case number of interrogations. The all-negative history can persist while the interval remains insufficient.

Starting from $u_0=H$, write $c=2er/(r-1)$. The best recurrence gives $u_k=c+(H-c)r^{-k}$. If $H\le r\ell$, zero observations suffice. Otherwise there is no finite worst-case strategy of this type when $c\ge r\ell$. In the remaining case the exact minimum is

$$
N=\left\lceil\frac{\log((H-c)/(r\ell-c))}{\log r}\right\rceil .
$$

This is for a fixed sign convention and an absorbing first positive. A sensor that can continue after a positive permits a different decision tree. The result optimizes terminal error after a possible correction, not instantaneous crossing error. See [budget](gate.py).

### A given time-ordered path with varying gain

No information arrives along a negative branch except stricter upper bounds. Delete a query that leaves its upper bound unchanged. For the rest, form an acyclic graph with origin $U_0=H$. Draw an edge $i\to j$ if $i<j$, $U_j<U_i$ and $U_i\le rL_j$. The first inequality on bounds makes a negative useful. The second makes a positive safe for the relaxed terminal problem. A node with $U_j\le r\ell$ can end after a negative too.

Every successful exposure list reduces to such a path. Conversely, along any such path all positive branches and the last negative branch meet tolerance. Shortest path length is therefore the exact minimum worst-case count on the prescribed grid. Thresholds need not be monotone. The implementation uses forecast geometry at 100 Hz and allocates 42% of the endpoint tolerance to ratio uncertainty. For an infeasible forecast it polls the full grid and records a fallback. The realized interval is recomputed at measured poses after refitting. These estimates are noisy. This graph theorem gives no coverage probability for their errors.

## 5. When to stop initial fitting

At adjacent compatible fits, take the newer model's minimum-norm anchor for each yaw $\psi$ on the desired turn. With a two-row right inverse $P_b$ for its cargo slopes, this nominal anchor is

$$
q(\psi)=P_b[e^{-i\psi}(Q_c+G/h)/\delta-1]
$$

where brackets denote real and imaginary coordinates. Predict its displacement with the older fit and subtract $G$. In the ambiguous family, use the same candidate $h$ in both fits. At fixed heading the error vector is affine in $h$, so its maximum norm over the prior is attained at an endpoint. When both ratios are fitted directly use each fit's own ratio.

For each fixed ratio choice the error has form $a_0+a_1e^{i\psi}+a_2e^{2i\psi}$. Its second derivative norm is bounded by $|a_1|+4|a_2|$. On a grid of spacing $\Delta\psi$ add $(|a_1|+4|a_2|)(\Delta\psi)^2/8$ to the maximum sample norm by the linear interpolation remainder. [The gate](learn.py) uses 17 headings, a 0.24 mm disagreement threshold and a 12 s cap. It bounds disagreement between two fitted anchor maps only. Both can be wrong together. The scan, null-space steering loops and achieved paths are judged separately.
