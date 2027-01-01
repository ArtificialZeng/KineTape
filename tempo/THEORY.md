# Can one torque input turn a free body in three dimensions?

[Experiments](README.md) · [Failure inference](OUTAGES.md) · [中文](../docs/tempo.zh-CN.md)

There are three questions with different answers. What can the continuous mechanism do with unlimited time? What can an idealized family of balanced strokes express? Can a bounded numerical planner infer those strokes and execute them in a single trial? Sections 2 and 4 give mathematical results for the first two. The third has experimental evidence only.

## 1 · Reduction at zero momentum

Let $R$ map body coordinates to space, $[x]y=x\times y$, and $q$ be unwrapped angles of axisymmetric rotors with fixed centers and fixed body-frame unit axes (columns of $W$). Let $v=\dot q$, $J$ be the diagonal axial inertia, $L$ the locked inertia of the assembly about its total center of mass, and $D$ positive diagonal viscous bearing damping. Remove translation of the center of mass. The kinetic energy is

$$
2T=\omega^T L\omega+2\omega^T WJv+v^T Jv .
$$

The rotors' transverse inertias and offsets enter $L$. No term depends on $q$. With no external wrench and zero initial momentum, $L\omega+WJv=0$. The rotor momenta are $Jv+(WJ)^T\omega$. Hence

$$
A=L^{-1}WJ,\quad M=J-(WJ)^TA>0,\quad
\omega=Cv=-Av,\quad M\dot v+Dv=g e_j u,\quad \dot R=R[Cv].
$$

Positive definiteness follows from the kinetic energy by the Schur complement. The input $u$ acts on **one fixed** motor with gain $g>0$. The other bearings are free, damped and unpowered. Define $K=-M^{-1}D$, $b=g M^{-1}e_j$ and $s=-K^{-1}b$. Then $K$ is stable, $Cs$ is nonzero, and

$$
D(q(T)-q(0))=g e_j\int_0^T u\,dt-M(v(T)-v(0)).
$$

At rest endpoints **one scalar integral resets all angles**, including the passive ones. Resetting the integral of angular velocity need not reset orientation because rotations at different times need not commute.

## 2 · Exact finite-time reachability with one input

**Claim.** In this continuous system, starting at rest, with any fixed positive symmetric input bound, arbitrary piecewise smooth inputs inside that bound and no prescribed deadline, every rotation in $SO(3)$ is attainable in finite time ending at $v=0$ and $q=q(0)$ if and only if

$$
\operatorname{rank}\big[Cb,\ CKb,\ \ldots,\ CK^{n-1}b\big]\ \ge 2 .
$$

This proof also works for stable invertible $K$ with $Cs\ne 0$ and the same kinematics. It imposes no angle stops, rate caps, minimum dwell times or sampling rules.

**Necessity.** Velocities starting from zero lie in the span $V$ of $b,Kb,\ldots,K^{n-1}b$. If its image under $C$ is a line, all rotations commute. At shape closure the generator integral is $C\Delta q=0$. Only the identity remains.

**Sufficiency, step 1.** Write $e=Cs/\|Cs\|$ and choose a positively oriented orthonormal frame $(e_1,e_2,e)$. Let $l=e_1^T+i e_2^T$. The rational function

$$
H(z)=lC(zI-K)^{-1}b
$$

cannot vanish identically. Its coefficients at infinity include $lCK^k b$ and at least one is nonzero by the rank condition. Choose a positive, arbitrarily small plateau input $\lambda$ such that $\nu=\lambda\|Cs\|$ satisfies $H(-i\nu)\ne0$. There are only finitely many excluded frequencies and no poles on the imaginary axis.

We can enter $v=\lambda s$ from rest and leave it for rest over fixed positive times. Indeed $s\in V$ by Cayley–Hamilton and the finite-time controllability Gramian is positive definite on $V$ (a null vector would annihilate $e^{Kt}b$ and all its derivatives). Both transitions use controls linear in $\lambda$. Choose it small enough to leave input headroom. Between them hold $u=\lambda$ so $v$ is constant and $R$ rotates about $e$ at speed $\nu$. Follow the resulting rest-to-rest command with its sign-negated copy. The whole command has zero area and resets the shape exactly. The copy need not undo the rotation.

**Step 2.** Perturb the interior of the first plateau without changing the rest or shape conditions. Let $p(z)=\det(zI-K)$, $P(z)=\operatorname{adj}(zI-K)b$ and $\partial=d/dt$. For a real smooth compactly supported bump $w$ strictly inside the plateau, use

$$
\delta u=p(\partial)w',\qquad \delta v=P(\partial)w'.
$$

The polynomial identity $(zI-K)P(z)=p(z)b$ gives the dynamics exactly. Both perturbations have compact support and zero integral, so the exit state and the second half need no modification. A sufficiently small signed multiplier respects the input bound.

The spatial derivative of the final rotation, identified with a vector via $\delta R(T)R(T)^T$, is $\int R(t)C\delta v(t)\,dt$. Express it in the plateau entry frame, with time measured from plateau entry. Its axial component is zero and the complex transverse component is

$$
\int e^{i\nu t} lC\delta v(t)\,dt
= H(-i\nu)\,p(-i\nu)(-i\nu)\int e^{i\nu t}w(t)\,dt .
$$

The sign follows from integration by parts with a positive Fourier exponent. A short positive bump gives a nonzero last factor. A second translated bump multiplies the result by $e^{i\nu h}$. Choose a shift $h$ with $\nu h$ outside $\pi\mathbb Z$. These two independently scaled perturbations therefore give two nonparallel tangents **at the same endpoint** of balanced commands. No large or infinite plateau is required.

**Step 3, from two tangents to exact coverage.** Here is the common semigroup argument used again below. Attitudes attainable with closed shape and rest endpoints form a semigroup $S$ under concatenation. Its closure is a group. For each rotation, positive powers approach identity along a subsequence by compactness, so the inverse lies in the closure. By the closed subgroup theorem this is a Lie subgroup. Right translation to identity puts the two tangents into its Lie algebra, which also contains their cross product. Thus the closure is all of connected $SO(3)$.

Density alone would not suffice. Take three copies of a smooth one-parameter attainable curve with nonzero spatial tangent, inserting fixed attainable words between copies. Spatial derivatives of the product are those three tangents rotated by their respective preceding products. By density the second and third prefixes can successively be chosen so the three vectors are independent. The inverse function theorem puts an open set $U$ inside $S$. For any goal $G$, density supplies $s_0\in S\cap G U^{-1}$. Then $G=s_0 u_0$ with $u_0\in U$, a finite concatenation. This is an existence proof with no useful uniform duration guarantee.

## 3 · A minimal physical example

With just one rotor, the rank is at most one. With two nonparallel axes, $C$ has rank two. The steady response $Cs$ is proportional to column one when motor one is driven. The instantaneous acceleration response $Cb$ is proportional to $CM^{-1}e_1$. They are independent exactly when $M_{12}\ne0$. If $M_{12}=0$, diagonal damping leaves rotor two stationary. Thus one motor and one passive rotor suffice within this class precisely for independent axes with nonzero inertial coupling.

For the [two centered spherical rotors](twin.py), $L$ is isotropic. The coupling is proportional to the cosine of the angle, while independence requires nonzero sine. At 0° the passive rotor moves but adds no axis. At 90° it adds an axis but never moves. Either way shape closure leaves identity. These are different physical failures. At intermediate angles the proof gives reachability. The time cost near a singular limit matters in practice.

For the six-rotor study, [modes.py](modes.py) checks the sufficient two-vector test using $Cs$ and $Cb$. The smallest measured sine is 0.0123. This is an evaluator diagnostic. The controller receives neither vector.

## 4 · A one-parameter stroke family

Assume **exact** action increments $F(x)=B\exp(x[X])$ over an interval about zero with $X\ne0$. A word is balanced when its offsets sum to zero. We assume these increments compose independently. The numerical experiment approximates this model.

**Claim.** Finite balanced words cover $SO(3)$ if and only if $X\times BX\ne0$.

If $BX=\pm X$ all products preserve the unoriented axis line. Otherwise consider $F(x)F(-x)$. Its spatial derivative vector is

$$
B\exp(x[X])(X-BX).
$$

The transverse part is nonzero. As $x$ varies, two such derivatives are nonparallel. Apply step 3 above to the semigroup of balanced words. This proof also gives a lower bound. For $a=X/\|X\|$, let $\alpha=d_{S^2}(a,Ba)$. Each prefix changes the image of $a$ by exactly $\alpha$, so any word attaining $G$ needs at least $d_{S^2}(a,Ga)/\alpha$ strokes when $\alpha>0$.

A pair of ports with nonparallel $X_1,X_2$ also suffices for **any** offsets $B_1,B_2$. In the closure of balanced words we can simulate balanced sequences of pure exponentials by replacing each factor with $F_j(0)^{m-1}F_j(x)$ along powers $B_j^m$ approaching identity. Pure commutators with parameters $x,y,-x,-y$ then lie in the closure. At $x=0$ their spatial derivatives $X_1-\exp(y[X_2])X_1$ include two nonparallel vectors as $y$ varies. This proves density. Some finite replacement has nonzero derivative by smooth convergence, so the open-set argument applies. A pre-existing signed input on either port can first be canceled and the remaining goal recomputed.

## 5 · From the theorem to commands

[solo.py](solo.py) tests a short burst and changes its repeat count to amplify a weak residual rotation. Each compound action uses a fixed balanced burst followed by a variable stroke. The burst left-multiplies the offset $B$, preserving the variable generator. The two samples at $x=\pm0.05$ determine the short relative logarithm and then $B$. The fit uses a known rate range to exclude wrapping. The planner projects its derivative onto the zero-sum subspace and solves for all durations jointly. It uses an empirical small-tilt cutoff and a finite iteration budget. This test can miss useful bodies. Failure to solve does not prove impossibility.

The continuous theorem permits waveforms the code does not generate. The ideal stroke theorem alone does not bound errors after discretization. The [mechanical envelope](OUTAGES.md) treats individual standard strokes. Numerical checks compare the recorded single-motor controls with a separate reduced integration. No hardware inference or priority claim follows.
