# Overlap · Two positions can resolve a mass change

[Experiment](README.md) · [Fitter](fit.py) · [Tests](../tests/test_overlap.py) · [Related control experiment](../ballast/THEORY.md)

## What is measured

Use the planar freely floating slide trees and the [normalized kinetic energy](../moor/THEORY.md) of Moor. All loads considered here sit on the same, initially unknown link. Let $M,C$ be empty mass and centered home inertia, $x=C/M$, and $z$ the slide slopes of that link relative to the empty center. A particular nonempty mode has total carried mass $m$, home vector $p$ of its combined center relative to the empty center, and intrinsic inertia $J$ about that point. With $t=m/(M+m)$, the increments in centered mechanical coefficients are

$$
\Delta Z=(t/x)\bar z z^\top,\quad
\Delta L=(t/x)\bar p z,\quad
\Delta I=(t/x)|p|^2+J/C.
$$

The three increments follow by eliminating translation before and after loading. They apply to an aggregate payload by the parallel-axis theorem. The force response to commanded motion and the yaw equation contain the same coefficients. [Wake](../wake/THEORY.md) describes the drive residuals. The estimate here allows each stage a separate $J$, point and coefficient, with the same empty model and drives. No mass additivity or center relation is imposed in this fit.

Assume sufficient excitation to identify the reduced coefficients exactly. From the [initial package and tree](../prism/THEORY.md), a disjoint pair or mixed path fixes $x$. Otherwise an unresolved end-loaded chain has $z=w$ or $z=-xdw$ componentwise. Choose a nominal $x_0$ and its $z_0$. Every compatible $z=y z_0$ has common positive $y$, with $y=1$ at the same end or $y=x/x_0$ at the opposite end. Fitting the same equations using $x_0,z_0$ gives a mode coefficient and a home vector

$$
a_s=D t_s,\qquad P_s=p_s/y,\qquad D=y^2 x_0/x.
$$

Indeed $a_s\bar z_0 z_0^\top/x_0$ reproduces $\Delta Z$, and $a_s \bar P_s z_0/x_0$ reproduces $\Delta L$. The fitted spin is unchanged. The unknown scale $D$ is common to all modes. In particular, ratios of differences of the recovered points are available without knowing physical lengths. The nominal $a_s$ need not be a physical fraction.

## A transfer with an unknown change in B

Measure three stages A, C (A and incoming B), and outgoing B. Write $a,c,b$ for their nominal coefficients. Let $u,v,v'$ be the masses of A, incoming B and outgoing B in units of empty mass. A is unchanged until release. B keeps its center on the link while its mass can change on release. Then

$$
a=D\frac{u}{1+u},\quad c=D\frac{u+v}{1+u+v},\quad
b=D\frac{v'}{1+v'}.
$$

If $P_A\ne P_B$, take

$$
r=\frac{P_C-P_B}{P_A-P_B}=\frac{u}{u+v}=\frac{a(D-c)}{c(D-a)}.
$$

The ratio is real in the ideal model. In noise the code takes the projection onto the line. For $0<r<a/c<1$ the only admissible scale is

$$
\boxed{D=\frac{ac(1-r)}{a-rc}}.
$$

Require also $D>b$. Thus $t_B=b/D$, $u=a/(D-a)$, $v=c/(D-c)-u$ and $v'=b/(D-b)$. The retained fraction $v'/v$ is identifiable without being specified. At the same end $x=x_0/D$, at the opposite end $x=x_0D$. The physical strokes and link masses relative to the payload follow from the [empty tree formulas](../prism/THEORY.md). Absolute mass does not follow. The lever and denominator conditions matter. The numerical lever cutoff and the final fraction check are practical heuristics.

A useful control assumes $v'=v$. It then suffices to solve

$$
\frac a{D-a}+\frac b{D-b}=\frac c{D-c},
\qquad
D=\frac{ab+\sqrt{ab(c-a)(c-b)}}{a+b-c}.
$$

For $\max(a,b)<c<a+b$ the displayed root is the unique one greater than $c$, since the upward quadratic is negative at $c$ and positive at infinity. If mass changed this constraint can yield a wrong answer or no physical solution.

If $P_A=P_B$ the first moment ratio disappears. With arbitrary $v'$ and unknown intrinsic inertias, each feasible $D>\max(a,b,c)$ produces another set of mass ratios. In the coincident control we construct pairs with $t_A/t_B$ and $t_C/t_B$ fixed, matching home vectors in nominal units and matching intrinsic inertias. Equal reduced metrics match the stationary pickup resets. On shedding mass with no impulse all remaining velocities are continuous. On each subsequent free segment shape and yaw dynamics are independent of constant translational velocity. This defeats identification under these channels. It does **not** prove an endpoint obstruction for every switching strategy. [Ballast](../ballast/THEORY.md) studies a related way to use the switches themselves.

## Motion and delivery

Write the yaw one-form as $I(q)d\phi+(\operatorname{Im}L+q^\top\operatorname{Im}Z)dq=0$ at zero angular momentum. Take an orthonormal two-column matrix $P$ satisfying

$$
z^\top P=0,\quad (\operatorname{Im}L)^\top P=0,\quad
P^\top(\operatorname{Im}Z)P=0.
$$

There are at least three dimensions after the first three real constraints for six slides. Choose one unit vector and impose orthogonality to it and its skew image to find a second. Every added $\Delta L,\Delta Z$ above has zero restriction on this plane. For an ideal path $q=P\eta$ starting at rest and home, yaw and cargo remain fixed for any of these loads. Exact motion in this plane is uninformative about the payload. We add a smaller distinct excitation, and test removing the larger motion. Lag, noise and reference tracking limit the actual hold.

During the joint phase the true B center has loaded-frame coordinate $R[p_B+z^\top q-t_C(p_C+z^\top q)]$. In the B-only phase replace $t_C,p_C$ by $t_B,p_B$. The policy adds the difference of these two coordinate changes up to release to its ordinary delivery estimate. It waits for settling and neglects residual drift. The evaluator keeps the actual velocities. All endpoint results are empirical.

## Context

[Free-flying space manipulator identification](https://www.sciencedirect.com/science/article/pii/S0921889022001993) and [online inertia estimation for grasped objects](https://arxiv.org/abs/2512.21886) address related parameter recovery problems. The statement here is conditional on a specific residual scale shared across stages and fixed locations on one link. No priority claim is made.
