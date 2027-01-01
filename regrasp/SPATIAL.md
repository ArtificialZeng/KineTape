# A spatial cut identity for a moving handoff

[Planar result](THEORY.md) · [Exact matrix experiment](spatial.py) · [All rows](spatial.json)

This extension asks what the centered mass matrices alone imply at the **same joint configuration**, before and after changing the holder of one rigid object. It applies to mixed three-dimensional revolute and prismatic trees, without requiring a fixed base, shared yaw or planar motion. It assumes more information than the planar controller currently recovers.

## Inputs

Root the tree at the original holder. Use free-base angular velocity in a common orthonormal frame and arbitrary joint speed coordinates. Eliminate the three translation coordinates by a Schur complement. Write $G,A,B$ for the empty, original-holder and receiving-holder metrics on angular and joint velocities. Supply these in a **common** unknown positive scale. Use rigid link inertias with any rotor contribution removed. Also supply the angular velocity column $u_i$ of each joint in this frame. For a prismatic joint it is zero. A revolute joint requires its angular axis in the chosen speed units. The object pose is continuous and its inertia is unchanged.

The identity uses three angular rows and a joint diagonal for each joint considered. No component mass, force calibration, length, absolute base pose, grasp point, center of mass, receiving-link label or parent array enters the decoder. Acquiring the required metric blocks and angular axes from noisy robot readings is an open problem here.

## Exact statement

Let $i$ denote a joint on the path whose downstream links acquire the payload. Drop its index on $u$. Define

$$
L=(A-G)_{\omega i},\qquad
K=(B-A)_{\omega i}-(A-G)_{\omega\omega}u,\qquad
D=(A-G)_{ii},\qquad E=G_{ii}-u^\top G_{\omega i}.
$$

Write $T(a)=a$ for a slide, $T(a)=u\times a$ for a revolute joint. Whenever $E\ne0$ and $T(L)\ne0$, the payload fraction in the combined mass is

$$
\boxed{\theta=-\frac{D}{E}
\left(1+\frac{T(L)^\top T(K)}{\|T(L)\|^2}\right).}
$$

All changed edges satisfying these conditions give the same number. A joint off the path has $(B-A)_{\omega i}=0$. Nonzero differences therefore identify changed joints without knowing the supporter. Inferring the entire path this way requires a nonzero angular-column difference at each traversed joint.

## Proof

Use axes centered at the empty center of mass. Write $M$ for empty mass, $m$ for object mass, $\mu=Mm/(M+m)$ and $r$ for the current object center. Normalize temporarily to true mass units. The instantaneous velocity field of a unit motion of joint $i$ on its subtree is $a(s)=u\times s+v$, with $s$ a point in the common frame. In a pure revolute joint $u^\top v=0$. For a slide $a$ is constant. Define

$$z=-M^{-1}\sum_{j\ \mathrm{downstream}} m_j a(s_j)$$

using the link centers $s_j$. This is the motion of the original holder relative to the empty center for this column. For the same point after it is grasped by a downstream link the relative derivative is $z+u\times r+v$. Its angular velocity column changes from zero to $u$.

In $E$ all intrinsic link spin terms cancel. Before removal of translation each downstream center contributes $m_j a(s_j)^\top(a(s_j)-u\times s_j)=m_j a(s_j)^\top v$. Removing translation subtracts $M\|z\|^2$ from the joint diagonal and leaves the angular cross term unchanged because the origin is centered. Thus

$$E=-M(z^\top v+\|z\|^2).$$

Let $J$ be object inertia about its center in the chosen frame. Centering the combined system adds orbital inertia with reduced mass $\mu$ and the object's intrinsic spin. This gives

$$
D=\mu\|z\|^2,\quad L=\mu r\times z,\quad
(A-G)_{\omega\omega}=\mu(\|r\|^2 I-rr^\top)+J.
$$

On a changed edge the angular cross-column difference is $\mu r\times(u\times r+v)+Ju$. Subtracting the added angular block applied to $u$ cancels both the common orbital term and arbitrary object spin, giving $K=\mu r\times v$.

For a slide, $z$ is a negative scalar multiple of $v$, so the ratio formed from $L,K$ is $z^\top v/\|z\|^2$. For a hinge both $z$ and $v$ are perpendicular to $u$. The triple-product identity yields $u\times L=-\mu(u^\top r)z$ and $u\times K=-\mu(u^\top r)v$. The same ratio follows. Substitution gives $\mu/M=m/(M+m)$. A common scalar on all input matrices cancels. This completes the argument.

## Numerical check and failure conditions

The evaluator builds 128 random spatial geometries of 6–10 joints each with translated and rotated bodies, offset joint axes, free base and anisotropic inertias. Each geometry is evaluated in all-slide, all-revolute and mixed versions. Across 384 configurations the changed-column detector recovered all 384 path sets. Across 786 traversed edges, 363 revolute, the largest absolute fraction error was $3.76\times10^{-12}$ or less. On the revolute edges, omitting the cross projection gave median absolute fraction error 0.01979. Each model is evaluated using the exact dense MuJoCo inertia matrices after eliminating translation and rescaling. The three versions of one geometry share their seed. There are no noisy trajectories or closed-loop 3D trials in this check.

Small $E$, small $\|T(L)\|$, unmatched scale factors and errors in the supplied angular columns can invalidate or severely amplify a noisy estimate. In particular planar hinges whose axes are perpendicular to the radius have $u^\top r=0$. The projected formula then has zero denominator. Helical joints with nonzero pitch are outside the statement. A mass matrix including unremoved motor inertia changes $E$. The path threshold in the code is numerical and carries no unit-independent noise guarantee.
