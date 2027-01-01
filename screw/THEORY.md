# What a locked body can tell us

[Study](README.md) · [Implementation](infer.py) · [Swapped mechanisms](twins.py) · [中文](../docs/screw.zh-CN.md)

The following are exact **identification statements in an ideal rigid-body model**. Finite precision decisions, noise thresholds and servo outcomes are evaluated separately. The variables of a joint are a signed angular vector $w$ and a translational vector $v$ per unit port displacement. In the neutral base frame, the virtual velocity field is

$$j(x)=w\times x+v=J\bar x,\quad J=([w]_\times\ \ v),\quad \bar x=(x^\top,1)^\top.$$

A single rigid attachment loads exactly one path in a tree. Each drive acts through one screw, with a drive scale absorbed in $J$. There are no loop constraints or changes in the unladen mechanism at attachment. All moments use one common reference frame.

## 1. Classifying a joint without moving it

Hold every port at neutral. Let $a$ be the specific acceleration of the origin in body coordinates, $\Omega$ its angular velocity and $\alpha$ its angular acceleration. With a fixed sensor offset $b$, virtual work on the downstream mass gives

$$u=b+\int j(x)^\top(a+\alpha\times x+\Omega\times(\Omega\times x))\,dm
=b+l^\top a+c^\top\alpha+\Omega^\top Q\Omega.$$

Here $l=\int j\,dm$, $c=\int x\times j\,dm$ and $B=\int xj^\top dm$. Expanding the double cross gives $Q=(B+B^\top)/2-\mathrm{tr}(B)I$. Also $[c]_\times=B^\top-B$. Hence 13 linearly independent design columns (including the offset) recover

$$B=Q-\tfrac12\mathrm{tr}(Q)I-\tfrac12[c]_\times,\qquad
G=\begin{pmatrix}B\\l^\top\end{pmatrix}=P J^\top,\qquad P=\int \bar x\bar x^\top dm.$$

**Rank law.** If the downstream mass affinely spans three dimensions, its pseudo-inertia $P$ is positive definite. Then $\mathrm{rank}(G)=\mathrm{rank}(J)$. A nonzero slide has rank one. For $w\ne0$, the skew block spans the plane perpendicular to $w$. Zero pitch gives rank two and nonzero pitch rank three. The right nullspace in the rank-two case is the angular axis. An invertible scaling of the bottom row preserves these results. The implementation uses 0.1 m and undoes this scaling where needed.

This works for **off-path joints** as well. A point mass, insufficient angular excitation, or an arbitrarily small pitch can defeat a rank decision. No uniform finite-noise pitch classifier follows from the exact rank law.

## 2. The load is a known input after measuring its wrench

Subtract the fitted empty reactions during a different loaded trajectory at the same locks. Let $F,T$ be the resulting force and moment at the base. For every working port, the *whole attached rigid body* moves with virtual velocity $j$.

$$\Delta u_i=F^\top v_i+T^\top w_i.$$

The increment is exactly zero off-path. A rank-six stack of wrenches recovers all working screws and the support in one regression. To recover mass $m$ and first moment $h=mr$, fit $F=ma+([\alpha]_\times+[\Omega]_\times^2)h$ with a rank-four design. The pitch is $w^\top v/\|w\|^2$, and the closest axis point to the origin is $(w\times v)/\|w\|^2$ when $w\ne0$.

**Alternative using translation slopes.** Write $p=j(r)$ from the loaded minus empty acceleration slope divided by $m$. Let $K=B-r l^\top$. Since $JG=\int jj^\top dm$ is symmetric, so is $[w]_\times K+p l^\top$. The identity $[w]_\times K+K^\top[w]_\times=[(\mathrm{tr}(K)I-K)w]_\times$ yields

$$(\mathrm{tr}(K)I-K)w=p\times l,\qquad v=p-w\times r.$$

Use $w=0$ for a slider, solve on the recovered axis for a hinge, or solve all three components for a screw when the matrix is invertible. These additional rank conditions matter. For example a hinge with the load center on the axis has $p=0$. [The follow-up](adapt.py) uses the symmetry of $JG$ as a soft constraint on wrench regression, and propagates the empty regression's covariance into low-rank fitting. Both are local statistical approximations.

## 3. A criterion for when order is guaranteed before motion

Consider two known, nonzero working twists $J_a,J_b$. The load is on a common path, so one joint precedes the other. Assume the mass between them is full dimensional and measurements are exact. Allow arbitrary strictly positive definite link pseudo-inertias.

**Pairwise theorem.** The locked observations guarantee their order for **every** such body if and only if the two row spaces in $\mathbb R^4$ have a nonzero intersection. The converse is existential. A particular data set with disjoint spaces may still identify its order.

*Proof.* For nonzero $z=J_a^\top u=J_b^\top v$, compute

$$z^\top(G_a u-G_b v)=z^\top(P_a-P_b)z.$$

It is strictly positive if $a$ precedes $b$, strictly negative otherwise. The same vector need not work for a different pair. Two helical joints always have an intersection. For two revolute joints the spaces are the linear forms vanishing on their homogeneous axis lines. Skew lines have no common such plane.

For necessity choose positive semidefinite $A,B$ with ranges $\ker J_a,\ker J_b$ respectively and positive eigenvalues on those ranges. Disjoint row spaces imply $L=(A+B)/2\succ0$ by the kernel test. Take any $C\succ0$. Assign three consecutive rigid masses in the two machines as follows, with a common downstream subtree if desired.

| Link | Order $a,b$ | Order $b,a$ |
|---|---|---|
| Before both ports | $C+B/2$ | $C+A/2$ |
| Between them | $L$ | $L$ |
| After the second | $C+A/2$ | $C+B/2$ |

Every actual link is positive definite and realizable by an ellipsoid with the given mass, center and covariance. Total pseudo-inertia matches. The downstream pseudo-inertia on port $a$ differs by $A$, on port $b$ by $-B$. Multiplication by the corresponding $J^\top$ kills both differences. All upstream and downstream signatures agree. Identical rigid cargo attached downstream adds identical locked signals at every base motion. This constructs two indistinguishable orders. $\square$

The theorem concerns **guaranteed pairwise identifiability** with an unrestricted choice of inertias. It says nothing about uniqueness under CAD priors or further graph constraints. The study controller still enumerates orders. It does not score itself using this theorem.

## 4. A common goal that forces a decision

The [constructed pair](twins.json) swaps X and Y revolutes through $+0.11 e_z$ and $-0.11 e_z$. The terminal Z revolute is common. $A,B$ are the unit-mass second moments of lines along those axes with axial variance 0.02. A common upstream slider bridges the difference in endpoint translations at a shared rotation $R_*=R_x(.33)R_y(.29)R_z(.30)$. Its direction is the normalized difference of the two rotation-induced offsets, its target the midpoint. Both mechanisms reach the goal inside the motor bounds.

With XYZ order the last motor angle equals $\mathrm{atan2}(-R_{01},R_{00})$. With YXZ it equals $\mathrm{atan2}(R_{10},R_{11})$. Indices start at zero. The middle cosines are positive on the command box $[-.6,.6]^4$. At angular tolerance $\epsilon$ the spectral norm of the rotation difference is at most $d=2\sin(\epsilon/2)$. Each relevant two-entry row lies within a disk of radius $d$ around its target pair of length $\rho$. For $d<\rho$ the angle can change by at most $\arcsin(d/\rho)$.

At $\epsilon=.015$ rad the feasible last angles lie in **disjoint** outer intervals $[.28434,.31566]$ and $[.38185,.41342]$ rad. Even perfect locked measurements and the exact reachable goal cannot yield one terminal coordinate vector for both machines. A randomized open-loop coordinate choice has at most half success on an equal mixture. This is a statement about terminal coordinates. It does not bound a general feedback controller, which can obtain information during motion. Both controllers in the example receive byte-identical locked records. Their first requested displacement is identical. The realized positions and motor efforts then differ.

## 5. A task move as an order measurement

Let $R_i(q)=\exp(q[w_i]_\times)$, $L_i(q)=\int_0^q R_i(t)dt$, and $R_{<i}$ the ordered prefix. The endpoint shift is $\sum_i R_{<i}L_i p_i$ and orientation is the ordered product. The identity follows by telescoping each transformation of the home point. By integrating that identity over downstream masses, the change in the **total first moment** equals the same sum with $p_i$ replaced by $l_i^+=l_i+mp_i$. Inactive joints stay locked in this prediction. The neutral masses themselves need never be identified separately.

For each candidate order compute the suffix $s_i=L_i l_i^++R_i s_{i+1}$ with zero tail. Its motor effort under specific gravity $a$ is

$$b_i+a^\top R_{<i}(R_i l_i^+ + [w_i]_\times R_i s_{i+1}).$$

This is the derivative of the first moment projected onto $a$. For an inverted pair the mixed derivative at zero changes by $w_i\times l_j^+ - w_j\times l_i^+$. Whenever each pair of different orders has some such nonzero difference, their analytic effort maps are distinct. Their equality sets have measure zero over displacements and gravity directions. A finite union still has measure zero. Thus a single generic joint displacement and attitude can separate these orders with exact measurements, even inside any open region of common progress if one exists. Adjacent sliders commute and are grouped. Finite noise, settling, small gaps or no common progress can defeat the inference.

## 6. What is actually certified

The [bounded-error veto](guard.md) proves a one-sided statement about the absence of commands on inactive joints under an absolute noise cap. It applies to adaptive observation prefixes. The choice to finish under the estimated twists and surviving orders remains heuristic. Trial 131055 is a counterexample to treating singleton order as a terminal accuracy guarantee.

## Prior work and scope

The pseudo-inertia interpretation builds on [Wensing, Kim and Slotine](https://arxiv.org/abs/1701.04395). [Inertial observability and transfers](https://arxiv.org/abs/1711.03896) analyze undetectable parameter changes. [Body morphology discovery](https://pubmed.ncbi.nlm.nih.gov/38091427/) and [body schema learning](https://arxiv.org/abs/2402.18675) provide adjacent research questions. We use the standard [product of exponentials](https://modernrobotics.northwestern.edu/nu-gm-book-resource/4-1-1-product-of-exponentials-formula-in-the-space-frame/) and wrench duality. The testable contribution here is the locked-port rank and order argument, its physical witness pair and the use of loaded first moments for one-move discrimination. Priority and external validation remain open.
