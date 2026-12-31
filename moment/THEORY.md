# Three poses for the entire gravity law

[Study](README.md) · [Implementation](compact.py) · [Change the direction](https://artificialzeng.github.io/KineTape/results/gravity.html?lang=en)

## Assumptions and conclusion

One scalar independent hinge or slide per edge in a fixed-base tree. Rigid markers are attached **anywhere** on their links. The base, persistent marker identities, calibrated port readings, gravity and unstrained spring reference are known. Each joint has an independent unknown linear spring with no preload. Assume exact static motor efforts, no other loads, and an open configuration domain. Let $s$ be the number of slides and $r$ the number of hinges.

The gravity-plus-spring law on **all poses and all gravity directions** is represented by $2s+3r$ real coefficients given kinematics. In the unrestricted interior physical family, this count is minimal. A generic triple of simultaneous configurations and independently varied, known gravity directions suffices to recover them. Even a **single fixed vertical direction** suffices for a generic triple of poses if every joint can feel gravity in its own row for some feasible parent orientation. In the worst case two static effort vectors cannot suffice. This counts poses with efforts. Jointly discovering unknown kinematics from full marker poses also uses a home pose frame and the [previous motion assumptions](../stranger/THEORY.md).

Generic means outside a measure-zero set in the variables allowed to vary. It does not give a noise floor. The statement concerns the specified gravity and spring law. No identification of general inertial parameters is assumed.

## Collapse the masses to joint-local terms

A rest point $c$ on link $j$ moves to $H_j(q)c$ with the usual affine action. At edge $i$ with parent $p$, write $H_i=H_p E_i(q_i)$. Let $R_i$ denote the rotational part of $H_i$. For each center $c_j$ the path sum of differences $H_i c_j-H_p c_j$ is exactly $H_j c_j-c_j$. Interchanging the mass sum and the path sum gives the total first-moment displacement

$$
 D(q)=\sum_j m_j(H_j c_j-c_j)=\sum_i R_p d_i(q_i).
$$

For a slide with rest generator $v_i$, its term is $d_i=q_i v_i M_i$, with $M_i=\sum_{j\in S_i}m_j$ on its subtree. For a hinge through $a_i$ with angular generator $\omega_i$, rotation $Q_i$, and orthogonal projection $P_i$ onto the axis-normal plane,

$$
 d_i=(Q_i-I)h_i,\qquad h_i=P_i\sum_{j\in S_i}m_j(c_j-a_i).
$$

This needs two independent scalars per hinge. Changing the chosen point along the hinge line has no effect. The full potential difference at unit up vector $z$ is

$$
 V(q,z)-V(0,z)=9.81\,z^\top D(q)+\frac12\sum_i K_i q_i^2 .
$$

Differentiate with respect to the motor coordinates. A local term contributes to its own motor and strict ancestors only. For an ancestor with world angular generator $\Omega$, the derivative of $R_p d_i$ is $\Omega\times R_p d_i$. At the joint itself the derivative is $R_p v_i M_i$ for a slide and $R_p(\omega_i\times Q_i h_i)$ for a hinge. [The implementation](compact.py) constructs precisely these columns.

## Recover the local coefficients

Order motors children first. Subtract already fitted descendant contributions from each motor row. The local block is independent of the unknowns at its ancestors.

- A slide has columns $9.81 z^\top R_p v_i$ and $q_i$. The first must be nonzero at some admissible parent orientation. Varying $q_i$ at such an orientation gives rank two.
- At a hinge, fix the parent orientation so that the effective up direction has a nonzero projection onto the axis-normal plane. Up to a nonsingular planar change of basis, the local columns are $\sin(\gamma q_i)$, $\cos(\gamma q_i)$ and $q_i$, with $\gamma=\|\omega_i\|>0$. These functions are independent on every open interval. Three samples can therefore attain rank three.

For an upright fixed base the two visibility conditions are the ones in the statement. For variable gravity one can always choose a favorable direction for each individual block. Each block has a minor that is a nonzero real analytic function of the three full observations. Their simultaneous nonvanishing has full measure by the finite union bound on the exceptional sets. Each local fit is thus unique, and the recovered coefficients predict the potential gradient everywhere, including unseen directions. For a hidden body, the same generic observations identify the motion tree after normalization by the home poses. No home effort is used.

The coefficients vary independently on an open physical set. Perturb a slide's local mass to adjust its subtree mass, or a hinge link's own first moment in the normal plane to adjust its two projected components. Process leaves first, compensating at ancestors. Sufficiently small changes preserve interior positive mass and allowed center ranges. Springs vary independently. Full column rank gives distinct laws for distinct coefficient vectors, so fewer independent linear coordinates cannot span the family. A single visible hinge with three free local parameters already defeats any two-pose scheme. Even adaptive choices leave a common transcript along a nonzero null direction through an interior parameter vector. If all joints are slides, two generic poses suffice.

**Failure cases.** A base yaw hinge parallel to fixed gravity feels no gravitational torque under any motor displacement. Rotating the gravity direction can reveal its transverse first moment. Nearly parallel axes have no uniform conditioning. For small angles the sine and spring columns can be almost proportional.

**An exact ambiguity.** Place a marker at $(0.10,0,0)$ m on a hinge through the origin parallel to $y$. A 90 g link with center at $x=0.12$ m and a 180 g link with center at $x=0.06$ m have identical transverse moments of 0.0108 kg m. With identical springs, every static port effort is the same for all poses and directions. Their masses differ by a factor of two. Dynamic acceleration measurements may distinguish them. [Regression tests](../tests/test_moment.py) include this pair, a vertical blind spot and the two-pose obstruction.

## Noisy execution and the entire sphere

For noise handling we use a larger linear representation to retain direct interval priors. Write $\theta=(m_j,h_j^{marker},K_i)$ with $h_j^{marker}=m_j(c_j-p_j^0)$ in rest coordinates. Its norm is at most $0.26\cdot0.065$ kg m. The derivative of the first moment at link $j$ with respect to an ancestor motor is

$$
 m_j J_{ji}+\Omega_i\times R_j h_j^{marker}.
$$

$J_{ji}$ is the linear velocity column of the **marker**. For a slide the second term is zero. We pass a component box to the optimizer. The true physical norm bound remains valid when enclosing the observation of the true body. For each descendant the error allowance before gravity scaling is

$$
 0.26\,e_{J_{ji}}+0.26\cdot0.065\left(e_{\omega_i}+\|\hat\omega_i\|(e_{R_p}+e_{R_j})\right).
$$

This follows by subtracting one factor at a time using true rotations of norm one and the measured generator. Sum over descendants, multiply by 9.81 and add the settled effort allowance for observed constraints. [Marker and screw bounds](../stranger/THEORY.md) supply the inputs. The coefficient LP reuses the box-corrected dual bounds from that study.

At the chosen pose, write $u_i(z)=b_i+c_i^\top z$. Take the midpoint of each scalar interval. If its half widths are $r_b$ and $r_c$, a simultaneous absolute error bound for every unit $z$ is $r_b+\|r_c\|_2+e_{geometry}$. This remains valid if the midpoint vector does not correspond to a single physical body. A separate static scorer gets the truth at zero gravity and the three basis directions after commitment. For the true residuals,

$$
 \max_{\|z\|=1}\max_i|\Delta b_i+\Delta c_i^\top z|
 =\max_i(|\Delta b_i|+\|\Delta c_i\|_2).
$$

Align $z$ with the worst coefficient vector, reversing for negative intercept. This attains the maximum. The dynamic check uses this one direction only. The direction of worst nominal effort need not maximize positional drift.
