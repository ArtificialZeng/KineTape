# Reconstructing a rigid motion law from the change in motor inertia

The question is whether a controller can infer how a previously unknown chain composes spatial motions. We assume one rigid pickup on a fixed-base tree of independent one-parameter screw joints. The argument concerns the **exact local coefficients** of the equations of motion at a regular reference posture. Recovering those coefficients reliably from a short noisy record is a separate problem.

## 1 · What the pickup reveals

Let $q$ denote motor coordinates, including signs and unknown fixed scales in the joint maps. A point at the load center of mass has body-frame linear and angular Jacobians $P,W$ with columns $p_i,w_i$. Write $J=[P^\top,W^\top]^\top$, $L=\operatorname{diag}(m1_3,I)$ with $1_3$ the identity, $m>0$, and $I$ positive definite central inertia. At the reference posture let $z$ be the upward unit vector. Measure the change in motor mass matrix, its derivatives and the change in static effort divided by gravity.

$$
G=J^\top L J,\qquad D_{ij,k}=\partial_k G_{ij},\qquad h=mP^\top z .
$$

This follows by subtracting kinetic and potential energy before and after rigid pickup at a common configuration. The load is the only physical change. Constant reading offsets, fixed armature and the old links cancel. Each nonzero joint twist on the path to the attachment has $G_{ii}>0$. Off-path rows vanish. These statements use rigid coupling without new constraints on the old joints.

In the simulator we regress measured effort against a constant, position, velocity, acceleration, acceleration-position products and quadratic velocities. Two regressions estimate coefficients at the same origin even though the observed trajectories differ. The actual mass matrix never enters the estimator. We ignore higher Taylor terms and differentiate measured velocities. Both choices matter under noise.

## 2 · A lift before full identification

Let $t=(z,0)$ be a unit lift. Then $h=J^\top Lt$. With $c=G^+h$, $Jc$ is the $L$-orthogonal projection of $t$ onto the range of $J$. Thus

$$
h^\top c=\Vert Jc\Vert_L^2\le m .
$$

Equality holds precisely when pure vertical translation is in the range. Full row rank of $J$ suffices. For a rank-six load this gives **both mass and a motor command** without knowing any axes. If the mass is unknown, equality cannot in general be tested just by reading this scalar.

For full row rank, define

$$
\gamma_k=\sum_{ij}(\partial_i G_{kj}-\tfrac12\partial_k G_{ij})c_ic_j,\quad
b=-G^+\gamma,\qquad \Delta q=Hc+\tfrac12 H^2 b .
$$

In local pose coordinates centered at the center of mass, write the metric as a translation block $m1_3$ and an orientation block depending only on orientation. A pure translation has zero Christoffel term. In the pullback, differentiating $G=J^\top L J$ in these coordinates cancels mixed second derivatives, leaving $\gamma=J^\top L\, d^2 f[c,c]$ for pose map $f$ at this velocity. Since $JG^+J^\top L=1_6$, the quadratic term in $f(q+\Delta q)$ cancels. The remaining error in position and local orientation is $O(H^3)$ for smooth kinematics. The claim is local and concerns the command, without servo lag, clipping or sensor error. A large pseudoinverse can make it unusable.

## 3 · Obtaining an order

For fixed-base trees, incomparable drives act on disjoint sets of bodies, giving zero mutual inertia. We assume every comparable pair has a nonzero coupling in at least one regime. This can fail under special geometry or cancellation. Under this assumption the observed graph is the undirected ancestor graph. Comparable vertices have nested closed neighborhoods. A strict superset is upstream. Equal neighborhoods give unbranched chains.

When neither $i$ nor $j$ is a strict ancestor of $k$, $\partial_k M_{ij}=0$. Moving $k$ applies a common rigid transformation to the affected subtree. Mutual kinetic energy of its internal velocities is unchanged, including velocity about $k$ itself. Incomparable components contribute zero. For each chain, try $k$ first and penalize squared derivatives indexed by $k$ inside the remaining suffix including $k$ and its external descendants. Dynamic programming minimizes the total over all admissible orders, requiring load carriers to precede other drives in the chain. Complexity is exponential in the largest tied neighborhood. If the true order is the only order satisfying these zeros it is recovered in exact data. The hypothesis is essential. Adjacent translations commute in the load map, for instance. We also score the complete parent array without forgiveness.

## 4 · From metric derivatives to an alternating product

Fix the correct path order, number its axes upstream to downstream, and suppose the load metric has rank six. Choose any full-column factor $XX^\top=G$ on this path. The rows $x_i$ are the coordinates of the body twists in a common orthonormal kinetic-energy frame. Indeed $X=J^\top L^{1/2}O$ for an orthogonal $O$. Use this same frame to express the Lie bracket $B$ of twists.

For a serial product of exponentials, the body twist of each joint is conjugated by the inverse downstream product. Differentiating gives $\partial_k x_i=B(x_i,x_k)$ for $i<k$ and zero otherwise. This differentiation uses a **fixed** energy frame, not a new factorization at each posture. Therefore

$$
D_{ij,k}=[i<k]\langle B(x_i,x_k),x_j\rangle+
[j<k]\langle B(x_j,x_k),x_i\rangle . \tag{1}
$$

There are $6\binom62=90$ scalar coefficients for an alternating bilinear product. Equation (1) is linear in all 90. This turns the usual forward derivative identity into an inverse problem for a hidden multiplication law.

### Nullity of the linear system

Suppose the first six $x_i$ form a basis. Use its coordinates $u_j$ even when this basis is oblique. For a homogeneous solution set $T(u,v,w)=\langle B(u,v),w\rangle$. For $i<j$, equation (1) forces $T(x_i,x_j,x_k)=0$ for $k\ge j$ and skew symmetry in $i,k$ when both are below $j$. Consequently every solution on the first six is uniquely of the form

$$
T(u,v,w)=\sum_{j=2}^6\big(v_j\Omega_j(u,w)-u_j\Omega_j(v,w)\big)
$$

where $\Omega_j$ is alternating and supported on coordinates $1,\ldots,j-1$. Each later $x_\ell$ forces $\Omega_j(\cdot,x_\ell)=0$ by the equations with second index $\ell$ and derivative index $j$. These conditions suffice. For a later derivative index $\ell$, $T(u,x_\ell,w)$ becomes a sum of alternating forms in $u,w$ vanishing on all later axes, as required by (1).

If the projections of the extra axes span the largest possible dimension on each prefix, the nullity at $n\ge6$ is $\sum_{j=2}^6\binom{\max(j-1-(n-6),0)}2$. This gives 20, 10, 4, 1 and 0 for six through ten axes. Generic unrestricted twists satisfy the prefix conditions. Constrained joint families can violate them.

## 5 · Six axes can suffice

Rigid motion is unimodular, so $\operatorname{tr}(\operatorname{ad}_u)=0$. Append the six linear trace equations to (1). Let all remaining solutions be $B_0+\sum_{a=1}^d y_aN_a$. Jacobi on the 20 increasing triples in a six-dimensional basis gives 120 scalar equations

$$
j_0+A y + Q (y_a y_b)_{a\le b}=0 .
$$

**Sufficient global uniqueness test for this order.** If the data are consistent with a rigid model and $\operatorname{rank}[A\ Q]-\operatorname{rank}Q=d$, the bracket is unique. Project away the column space of $Q$. The remaining linear map is injective on $y$. This also explains why choosing a different particular solution, including the true bracket for a proof, cannot change the rank difference. Its effect on the linear columns lies in the span of $Q$. The test can be inconclusive even for an identifiable system.

**Exact witness.** Set $m=1$, $I=1_3$, use ordinary twists in linear-then-angular order and choose these rows.

```text
-1  0  0   0  1  1
-1  1  1   0  0  1
-1  1  1  -1 -1  0
 1  0  0   0 -1  1
 0  1 -1  -1  0  0
 1  1  0   1 -1 -1
```

Each is a realizable screw with its own scale and pitch. Use the actual bracket $[(p,w),(p',w')]=(w\times p'-w'\times p,w\times w')$ as $B_0$. The file [witness.py](witness.py) uses integer tensors and rational linear algebra. The ranks of (1), (1) plus traces, $Q$, and $[A\ Q]$ are respectively **70, 75, 67, 82**. Thus $d=15=82-67$. This is a constructive global example in the exact ordered model.

**Generic local consequence.** At this witness the differential in the 90 bracket coefficients of the combined linear, trace and Jacobi equations has full column rank. A nonzero 90-row minor remains nonzero on an open dense set of unrestricted ordered twists and physical energy parameters. To see this, work in the energy coordinates given by a positive mass square root and a Cholesky factor of central inertia. Entries of the true bracket and this minor are rational functions with nonzero denominators there. Clearing denominators gives a nonzero polynomial by the witness. The inverse function theorem on those rows gives local isolation for each such true bracket at fixed data. This argument gives no generic global guarantee and no automatic result for a fixed subclass such as six pure hinges.

## 6 · Read out geometry and mass

In the physical frame $\operatorname{tr}(\operatorname{ad}_u\operatorname{ad}_v)=-4 w_u\cdot w_v$ because the two diagonal blocks of each adjoint are angular cross-product matrices. Its kernel is exactly the three-dimensional translation space. Let $F$ have orthonormal columns spanning that kernel in energy coordinates, and solve $Xa=h$. Then

$$
m=a^\top a,\quad p_i^\top=x_iF/\sqrt m,\quad
z=F^\top a/\sqrt m,\quad [w_i]_\times=F^\top\operatorname{ad}_{x_i}F .
$$

Recover $I$ from $G-mP^\top P=W^\top I W$ using the angular right inverse. The columns give scaled, signed screws at home about the load center. The ordered product of exponentials predicts center displacement and orientation change at finite commands. Internal link shapes, absolute position and individual old link inertias are outside this claim.

Changing $F$ changes the reported spatial frame. Once up is aligned, any horizontal orthogonal transformation, including reflection, preserves the data. Angular vectors transform with the extra determinant sign. Absolute compass direction and handedness remain ambiguous. The vertical command needs neither. Offline shape scores use a single orthogonal alignment at home, with no alignment per query.

## 7 · Finite records

The numerical implementation approximates derivatives and uses singular-value cutoffs. It projects the initial estimate onto rigid motions. Holding the latent upward vector fixed leaves six local coordinates for the translation plane and nine entries of an invertible angular map. The fit uses the metric derivative and a weighted gravity Hessian, with $K_{ij}/g=m z^\top(w_i\times p_j)$ for $i\le j$ when $K$ is the change in static stiffness. This projection uses extra measured data beyond the exact bracket theorem. A separate cold fit measures how much initialization matters.

The stopping rule checks compatibility of the current command with a preceding estimate from a nested record. The two estimates can share the same bias. This rule supplies neither a universal error bound nor a safety certificate. The [earlier bounded study](../warrant/THEORY.md) used a different sensor interface and assumptions.
