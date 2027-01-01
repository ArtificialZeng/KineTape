# Is another measurement warranted?

[Protocol](BOUNDARY.md) · [Algorithm](reach.py) · [Decisions](boundary.json) · [Results](summary.json)

An initial command that hits its travel limit may still admit another solution. A poor local inverse solution or a large covariance does not by itself establish infeasibility. Here the controller tests the entire *destination* box $[-0.5,0.5]^n$ of its fitted model before deciding whether to collect another measurement. This bound is a software choice. Intermediate readings and feedback references can go outside it.

## Two short rigid motions

Split the predicted cargo transform about the home center as $L(q)S(q)$ after the first $\lfloor n/2\rfloor$ joints. Let the target be $T$. Compare $L$ with $R=TS^{-1}$, computing the inverse product in reverse order with negated travels. Use position tolerance $\tau=0.001$ m and angular tolerance $\alpha=\pi/360$ rad. If a solution exists then

$$
\lVert x_L-x_R\rVert \le \tau + \alpha d,\qquad
\lVert Q_L-Q_R\rVert_2\le \alpha,
$$

where $d$ bounds the inverse suffix translation norm. Indeed, right multiplication by $S^{-1}$ introduces a position discrepancy bounded by the rotation discrepancy times that translation. The spectral distance of two rotations is $2\sin(\theta/2)\le \theta$.

For a box with center $c$ and half widths $h$, let $Q_0=Q_L(c)$. Freeze $Q_0$ throughout this local linearization. Use the six-vector

$$
r(q)=\left(x_L-x_R,\ \operatorname{vee}\left(\operatorname{skew}[(Q_L-Q_R)Q_0^\top]\right)\right).
$$

Here skew takes half the difference with the transpose. The norm of the axial vector is bounded by the original spectral norm. The orientation residual can be small near a half-turn. We use a necessary condition only.

## Remainders and elimination

Follow any straight segment $c+t z$, $|z_i|\le h_i$, $0\le t\le1$. For each factor of either short product let $p_i,w_i$ denote its linear and angular screw coordinates. Put $s_i=|c_i|+h_i$, $a_i=\lVert w_i\rVert h_i$, and $A_i=\sum_{j<i}a_j$ in product order. Its translated origin has norm at most $\lVert p_i\rVert s_i$, speed at most $\lVert p_i\rVert h_i$ and acceleration at most $\lVert p_i\rVert h_i a_i$. These follow by integrating the rotated generator. The prefix rotation has derivative norms at most $A_i,A_i^2$ by the product rule. Taylor's theorem thus bounds the position and rotation linearization remainders for that product by

$$
b_p=\tfrac12\sum_i\lVert p_i\rVert(s_i A_i^2+2h_i A_i+h_i a_i),
\qquad b_R=\tfrac12\left(\sum_i a_i\right)^2 .
$$

Use $d=\sum_{i\in S}\lVert p_i\rVert s_i$. Let $J$ be the derivative of the six-vector at $c$. For some $e$ satisfying separate position and angular norm bounds $P=\tau+\alpha d+b_p^L+b_p^R$ and $H=\alpha+b_R^L+b_R^R$, any feasible increment must solve $r(c)+Jz=e$.

For **any** matrix $A$ with six columns, $z=-Ar(c)+(I-AJ)z+Ae$. Consequently each surviving coordinate lies in an interval centered at $c_i-(Ar(c))_i$ of radius

$$
(|I-AJ|h)_i + P\lVert A_{i,1:3}\rVert + H\lVert A_{i,4:6}\rVert.
$$

The implementation takes a truncated pseudoinverse for $A$. It also rejects boxes violating the direct component bounds on $r(c)$. Intersect, then bisect along the remaining axis with largest width weighted by $\lVert w_i\rVert+2\lVert p_i\rVert$. Emptying the queue excludes a destination under the fitted model in exact arithmetic. Hitting a search cap leaves reach **unknown**. A surviving box alone cannot justify a motion.

## Limits of the experiment

The implementation uses ordinary floating point with small margins. It has no outward rounding proof. It treats the fit as fixed. Identification errors, movement during the hold, actuator constraints, obstacles and computation time are outside this argument. The evaluator uses the same calculation with true geometry and checks attempted physical continuations independently in MuJoCo. Neither establishes an independently certified global impossibility result.

On the [original four extra visits](limits.json) the fitted test would have excluded 480610 and 480630 and left the two successful visits open. This retrospective finding motivated the [new 36-pair test](BOUNDARY.md). It is also possible to screen cases much more cheaply by testing a single fitted endpoint. The [local comparison](shortcut.json) did slightly better on visit count in this sample. The practical advantage of searching the whole box remains open.
