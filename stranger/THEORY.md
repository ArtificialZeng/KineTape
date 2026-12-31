# What two transitions can identify

[Study](README.md) · [Controller](policy.py) · [Moving regressor](inflight.py) · [Two-tick experiment](ticks.py) · [中文](../docs/stranger.zh-CN.md)

## Statement

Consider a fixed-base tree with $n$ moving rigid bodies, one independently actuated scalar hinge or slide per edge, one rigid pose marker at the center of mass of each body, and one unknown port permutation. The fixed base is marker 0. Marker identities persist. The unknown equivalent screw of each joint includes its gain and polarity. Masses and independent zero-preload motor spring coefficients are unknown. Known quantities are gravity, rotor armatures, viscous damping and isotropic rotational inertia about each center. There are no contacts or hidden passive links.

Use the velocity-first update $v^+=v+h a$, $q^+=q+h v^+$, with damping evaluated at $v^+$ and gravity, spring and rigid-body terms evaluated at the old state. At fixed state the map from applied port effort to acceleration is invertible affine. Start at $q=v=0$. Use exact pose, port coordinate, velocity and applied effort data. Restrict motions to the principal branch of each joint rotation, for instance by bounding excursions below $\pi/2$. The true axis in each hinge misses its own center of mass. Slides have nonzero gains.

**Proposition.** For any such fixed body, two successive independent, absolutely continuously distributed effort vectors with sufficiently small excursions determine, with probability one,

1. the entire rooted incidence tree, the port permutation, all joint types and equivalent screw vectors in the rest frame, and
2. all $n$ masses and all $n$ spring coefficients.

Three pose frames are used, including the initial rest frame. One transition from this rest state cannot determine the spring coefficients in general. This is an identifiability statement about a discrete plant. It is independent of body size in transition count only. Every transition involves all channels and full-body tracking. Generic uniqueness has no uniform finite-precision implication.

### A. Recovering the unknown tree

Let $T_i(s)$ map marker coordinates to world coordinates. Normalize away every marker's rest attachment by $H_i(s)=T_i(s)T_i(0)^{-1}$. For a true directed edge $i\to j$ with port $m$ the rigid-body product gives

$$
 H_i(s)^{-1} H_j(s)=\exp(\widehat{\xi}_m q_m(s)).
$$

Here $\xi=(\omega,v)$ is a spatial twist in rest coordinates. Reversing a pair negates the logarithm. Slide gains equal $\|v\|$, hinge gains equal $\|\omega\|$, and the perpendicular point of the hinge line is $\omega\times v/\|\omega\|^2$. A point along that axis cannot be localized further from motion alone.

The first nonzero port vector $q^1$ has a density by the affine update. Almost surely every component is nonzero. For each unordered marker pair and possible motor, the first observation fixes its **only** candidate twist, the principal logarithm divided by that motor's displacement. A pose with rotation angle $\pi$ cannot be a true edge under our excursion bound. Retain a candidate only if its exponential at $q_m^2$ matches the second relative displacement.

Conditional on the first transition, $q^2$ also has a density. For a false pair and port there is at least one other port $k\ne m$ on the actual simple path between the markers. The path product contains its one nonzero twist factor exactly once, possibly inverted. Hold every coordinate except $q_k^2$ fixed. The candidate prediction is fixed. The true product has the form $A\exp(\pm\widehat{\xi}_k q_k^2)B$ with fixed invertible $A,B$. Equality holds on at most a discrete set of the remaining coordinate. Those slices have zero measure. A finite union over all false candidates still has measure zero. The surviving edges form the true tree. Orient away from marker 0 to fix signs.

This argument does not require generic axis placement. It does require a sufficiently rich joint distribution. [Two nonisomorphic slide trees](notes/02_alias.md) agree along an entire one-dimensional command curve even with distinct per-port displacement ratios. [One planar motion](notes/01_one.md) generally admits many hypothetical trees with unrestricted gains. In the scored reaching experiments the motor inputs are deterministic. Their evidence comes from the observed candidate sets.

### B. Recovering mass and stiffness

Write $J_{ji}$ for the three-vector velocity of marker $j$ per unit velocity of motor $i$ and $L_{ji}$ for its angular counterpart. Both vanish unless $i$ lies on the path to $j$. Let $b_j$ be the linear acceleration of marker $j$ minus the gravity vector and $\alpha_j$ the angular acceleration. The motor equation after subtracting known terms is

$$
 y_i = u_i-D_i v_i^+-I_i^{rotor} a_i-\sum_j I_j L_{ji}^{\mathsf T}\alpha_j
     = \sum_j m_j J_{ji}^{\mathsf T} b_j + K_i q_i .
$$

The rotational inertia tensor is $I_j$ times identity, so the gyroscopic cross term vanishes. The measured difference $(v^+-v)/h$ is the discrete acceleration in these equations. No integrator-independent assertion is being made.

Index each link by its incoming edge and order children before parents. The mass matrix of this **linear regression** has entries $A_{ij}=J_{ji}^{\mathsf T}b_j$ and is triangular because only descendants contribute. At the first transition the spring column block vanishes. Each diagonal entry as a function of the acceleration vector has coefficient $\|J_{ii}\|^2$ on $a_i$, which is nonzero by the center-of-mass assumption. Thus each zero diagonal is a hyperplane of probability zero. The first equation recovers all masses given the kinematics inferred from both transitions. At the second transition every $q_i^1$ is nonzero almost surely. Solve

$$
 m=(A^0)^{-1}y^0,\qquad K_i=(y_i^1-(A^1m)_i)/q_i^1 .
$$

The first update from zero deflection is independent of every $K_i$. Changing an interior spring value preserves all one-transition observations. This proves the lower bound for the joint identification problem. At general sampled states one can instead test the factors $A_{ii}^r q_i^s-A_{ii}^s q_i^r$ by [block triangularity](notes/06_mass.md).

**Instability.** There is no lower margin on the first regression diagonal, the conditioning of its triangular inverse, or $|q_i^1|$. Even with exact geometry and mass, an uncertainty of $\eta$ in the second effort can mask spring changes up to $2\eta/|q_i^1|$ when the prior permits them. This last argument assumes uncertainty in the actual applied effort. A known exact actuator command would remove that particular source of ambiguity. In the [numerical experiment](data/ticks.json), seed 86005 exposes finite precision failure even without injected error. The controller never treats this two-step formula as a stopping certificate.

## Bounded noise in the reaching experiments

All bounds below apply to the declared sensor and mechanics model. Numerical evaluations use ordinary floating point. The logging code checks the bounds against hidden truth after decisions.

### Screw and position errors

Use spectral norm for rotations and Euclidean norm for vectors. Suppose each marker position is accurate to $\rho$ and orientation to geodesic angle $\alpha$, both including the initial frame. For normalized displacements $H_i=(R_i,t_i)$ we have rotation error at most $2\alpha$ and translation error at most $2\rho+2\alpha\|\hat p_i^0\|$. For pair $i,j$ let the observed relative translation be $\hat d$. Its error is at most

$$
 E_d=4\rho+2\alpha(\|\hat p_i^0\|+\|\hat p_j^0\|+\|\hat d\|).
$$

For a true edge the relative rotation angle changes by at most $4\alpha$. The vector logarithm has inverse-Jacobian norm $\theta/(2\sin(\theta/2))<1.25$ up through angle $1.6$ rad. This covers the observed operating range, including the short geodesic to the measurement. We conservatively allow $E_\omega=8\alpha$. Write $d=V(w)v$ with $V(w)=\int_0^1\exp(s[w]_\times)\,ds$. Its inverse norm obeys the same bound, and $\|\Delta V\|\le E_\omega/2$ by integrating rotation perturbations. Therefore $E_v=1.25(E_d+E_\omega\|\hat v\|/2)$ bounds translation-log error.

For each pair and motor, [the detector](sense.py) projects the stacked log components onto the measured vector of motor coordinates. Reject if either residual norm exceeds the corresponding stacked error budget. The coefficient error is at most that budget divided by the motor track norm. Require exactly one viable pair and one type per motor and a connected tree. Enforcing zero hinge pitch costs at most the magnitude of the removed parallel component in extra uncertainty. This is sufficient and can be conservative.

For a new motor value $q$, twist radii $e_w,e_v$ imply rotation and translation error at most

$$
 |q|e_w,\qquad |q|e_v+q^2 e_w\|\hat v\|/2.
$$

For composition, add both local error radii and charge parent rotation error times the estimated child translation norm to the translation error. Applying to the measured rest center gives the position radius. The hold test uses the true marker coordinates.

### Moving inverse dynamics

At a measurement, transform the rest screw by the observed motion of its parent $i$. For child or descendant center $p$ the linear Jacobian column is $R_i(v+\omega\times R_i^\top(p-t_i))$, and the angular column is $R_i\omega$. For each center, write $u_l=J_l\dot q_l$, $s_l=L_l\dot q_l$ in ancestor order. Differentiating the moving spatial axes gives

$$
 b=J\ddot q-g+\sum_l s_l\times\left(u_l+2\sum_{k>l}u_k\right),
 \qquad
 \alpha=L\ddot q+\sum_l s_l\times\sum_{k>l}s_k .
$$

Indeed the derivative of axis $l$ under an earlier twist $k$ is their Lie bracket. Its linear contribution evaluated at the moving point is $s_k\times u_l-s_l\times u_k$. Adding the point derivative $s_l\times\sum_k u_k$ cancels the earlier terms and doubles the later ones. [The implementation](inflight.py) sums distal to proximal, using zero columns off the path. For a dot or cross product, a valid error allowance is $e_a(\|\hat b\|+e_b)+\|\hat a\|e_b$. Apply it recursively and multiply each mass-column error by the mass upper bound. This includes dynamic terms from the measured marker errors. Exact encoder positions and velocities are assumed. The settled experiment uses only gravity and spring terms with a separately audited residual allowance.

### Stopping on the task

For $\theta=(m,K)$ retain the box intersected with $|X\theta-y|\le d$, where $d$ includes regressor and current errors. For each requested holding-effort row bound its maximum and minimum on that polytope. Add the target geometry error to the half width. Use the midpoint as the constant feedforward command. A pair of extreme parameter fits on the widest output guides the next motion. The acquisition score is heuristic.

For numerical caution the [policy](policy.py) re-evaluates any nonnegative dual candidate $w$ for constraints $C\theta\le b$. With box center $c$ and radius $r$, put $z=a-w^\top C$. An upper bound on $a\theta$ is $w^\top b+zc+|z|r$. The complementary bound follows by negation. See [the scalar minimax argument](notes/07_robust.md). The bounds concern nominal positions and efforts. Stability under real controller dynamics is evaluated separately.
