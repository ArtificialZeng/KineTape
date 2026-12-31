# Directed ancestry from one-way joint motion

[Study](README.md) · [Exact arithmetic examples](bounds.py) · [中文](../docs/bough.zh-CN.md)

Consider a fixed-base rigid forest, one independent revolute coordinate per moving link. Motor scales may be unknown and signed. Constant diagonal rotor inertia, coordinate-local springs, gravity and velocity-dependent drive forces continuous at the probe are allowed. Every drive can report reaction effort even when holding its coordinate. There are no contacts or cross-joint transmission forces during discovery. The equations are expressed in measured port units. Unknown gear ratios are incorporated by virtual work.

[Branch-induced inertia sparsity](https://journals.sagepub.com/doi/10.1177/0278364905054928) and [learning morphology from proprioceptive signals](https://pubmed.ncbi.nlm.nih.gov/38091427/) are established lines of work. We use the former in the inverse direction, derive a one-sided way to orient the visible couplings, and ask how much of the resulting graph is required to allocate simultaneous movements. This is a derivation for scrutiny, without a claim of priority.

## 1. Which way does the coupling run?

Move only port $j$, with all other coordinates fixed during this stroke. At an acceleration change, position and velocity are continuous. From $\tau=M(q)\ddot q+b(q,\dot q)$ we get

$$
\frac{\tau_i^+-\tau_i^-}{\ddot q_j^+-\ddot q_j^-}= M_{ij}(q).
$$

Consider the change in this column as $j$ itself moves. For $i\ne j$ there are three cases.

- Incomparable joints have no common moving descendant. No link contributes to their kinetic cross term, so $M_{ij}=0$.
- When $j$ is upstream of $i$, changing $q_j$ moves all common descendants and the axis of $i$ by the same rigid rotation about the axis of $j$. Their kinetic cross term is unchanged. The diagonal $M_{jj}$ is constant for the same reason.
- When $i$ is upstream of $j$, collect the entire subtree below $j$ into one body with its other joints held. In a frame with origin on axis $j$, let $R$ denote rotation about that axis, $h$ the initial first moment and $I$ the initial inertia about the origin. The upstream twist there is $(v_i,\omega_i)$ and the angular generator of $j$ is $\omega_j$. The cross term is

$$
v_i^T(\omega_j\times Rh)+\omega_i^T R I R^T\omega_j .
$$

Since $R^T\omega_j=\omega_j$, it has the form $c+a\cos(g_j q_j)+b\sin(g_j q_j)$. The amplitude is generically nonzero. For example, two parallel but displaced axes with an eccentric mass give a nonconstant first term. For each ancestor pair the coefficients are analytic in the geometry and inertial parameters and are not identically zero, even with intermediate joints locked. The exceptional sets for finitely many pairs form a null set in the generic continuous model. This statement need not hold for manufactured mechanisms with symmetries.

**Conclusion.** A change in the measured entry certifies that $i$ is strictly upstream of $j$ in the stated exact model. In a generic forest, two distinct switch poses on each stroke suffice almost surely for full directed ancestry, excluding phase coincidences and turns differing by a full revolution. Three distinct phases deterministically detect every nonconstant sinusoid, since a line intersects a circle at most twice. Transitive reduction gives the parents. The starting pose may change between strokes. No return, external marker or known gains are required for this topology result. This uses vector-valued effort readings and ideal switches.

If each effort has absolute error at most $\epsilon$ and the switch size is $A$, the column error is at most $\eta=2\epsilon/|A|$. The observed range exceeding $2\eta$ is sufficient positive evidence. Absence of this event is inconclusive. An off-diagonal magnitude greater than $\eta$ certifies comparability. The converse requires adequate signal. When comparability is complete, an ancestor's comparable set contains each descendant's set. Strict containment orients comparable pairs. Equal neighborhoods need further information. The implementation also uses the independently fitted task path.

### A sharp minimum movement for this test

Consider the scalar constant hypothesis against an arbitrary constant plus a sinusoid with unknown phase and amplitude at least $L$. Each column observation has arbitrary error at most $\eta$. All headings lie inside a prescribed physical joint arc of width $0\le\Delta\le\pi$. The largest guaranteed noiseless range is

$$
L(1-\cos(\Delta/2)).
$$

A sinusoidal maximum at the middle gives the upper bound, even with infinitely many queries. Take the two endpoints and the middle. The least range is the minimum width of their triangle on the unit circle, times $L$. A triangle's minimum width is its shortest altitude, here the sagitta opposite the endpoint chord. The minimum width occurs at a side normal since between changes of supporting vertices its positive width is a concave sinusoidal arc. This proves attainment.

Uniform separation is possible exactly when the range above exceeds $4\eta$. Sufficiency follows by testing against $2\eta$. For necessity let an alternative attaining the bound and its midrange constant share the pointwise average of their outputs. This uses at most $\eta$ error in either world for every possible query in that arc. Even adaptive sampling within the arc cannot resolve them. Two fixed samples can always coincide for an appropriate phase. The guarantee concerns the scalar response under independent bounded reading errors. Mechanical side information may help. The simulation does not know $L$.

## 2. Nine ordinary effort samples instead of acceleration switches

There is also a noiseless rank test. During a constant nonzero acceleration interval for port $j$, take nine effort readings equispaced in **port coordinate**, not time. The angular step is not a multiple of $\pi$. With $i\ne j$, write $q=q_j$ and $a=\ddot q_j$. The single-moving-coordinate Lagrange equation is

$$
\tau_i=M_{ij} a+(\partial_j M_{ij}-\tfrac12\partial_i M_{jj})\dot q^2+G_i(q).
$$

Here $G_i$ is a constant plus a first harmonic by rigid rotation and the stationary drive assumptions. For an upstream $i$, $\partial_i M_{jj}=0$. For a downstream $i$, $M_{ij}$ and $\partial_i M_{jj}$ are constant in $q_j$. The identity $\dot q^2=\mathrm{const}+2a q$ therefore gives the samples

$$
u_k=c_0+c_1 k+(a_0+a_1 k)\cos(k\phi)+(b_0+b_1 k)\sin(k\phi).
$$

Phase offsets are absorbed into the coefficients. Only an upstream port can have a nonzero harmonic slope $(a_1,b_1)$, and it does whenever $M_{ij}$ is nonconstant.

Let $d_k=u_k-2u_{k+1}+u_{k+2}$. The four-by-four determinant of $d_{r+s}$ for indices 0 through 3 is nonzero iff this harmonic slope is nonzero. Indeed the affine term vanishes, while the double-root terms at $z=\exp(i\phi),\bar z$ retain slopes multiplied by $(1-z)^2$ and its conjugate. For one root the matrix of $(A+B(r+s))z^{r+s}$ factors through the columns $z^r,rz^r$ with middle block $[[A,B],[B,0]]$. The four columns for the two distinct nonzero roots form an invertible confluent Vandermonde matrix. Both slopes vanish or neither does. [A rational example](bounds.py) checks the determinant by permutation expansion.

This gives a finite generic orientation test without knowing the gain or measuring instantaneous jumps. Small angles make its determinant very ill-conditioned. **It is not the numerical method tested on the packet archive.** The [interior-only test](interior.md) instead fits the downstream model to ordinary time samples across the three smooth segments, with a bounded gain grid.

### A physical ambiguity

Two coaxial vertical hinges, each with axial inertia one, share the same axis and have no gravity torque. Assign reflected rotor inertia one to the root and two to the distal joint. In either labeling the joint inertia has diagonal three and off-diagonal one. Choose identical port springs and damping across the two worlds. Swap the order and assign rotor inertia by depth again. The full effort law and an end marker rotated by the sum of both coordinates are identical. Even all possible motions cannot reveal that order through these sensors. An undetected pair is not automatically a pair of independent joints.

## 3. How much of the tree does a task require?

An end marker moved by a single joint traces an arc exactly when that joint lies on its path and the point is off-axis. For a sub-turn, three distinct noncollinear samples determine the circle, including the axis line. The motion direction and angle increment determine the signed generator in port units with an unwrapping convention. Once path order is known, undo previously moved ancestors from the measured axis to obtain its home generator. Earlier motions of downstream joints may shift the marked material point but leave the upstream axis unchanged. The numerical code refines candidate paths from the observations. It estimates no 3D shape for invisible limbs.

For a task path $P=(p_1,\ldots,p_m)$, let $C(h)$ be the visible path joints comparable with an off-path port $h$. It is a prefix ending at the last shared moving ancestor. This includes depth zero for another root and depth $m$ if an invisible branch leaves after the last tool joint.

**Structural isolation.** For any simultaneously moving set $B$ of secondary ports, the path rows outside $\bigcup_{h\in B} C(h)$ are independent of their motion **conditional on the measured task coordinates, velocities and accelerations**. This follows directly by summing inverse dynamics over the descendants of each retained joint. No activated branch is in that sum or among its kinematic ancestors. A moving side branch can still alter the actual trajectory through the other rows of the forward dynamics. Accuracy of the response model, its derivatives and the cargo dynamics still matter.

For a separate linear design problem, suppose the excluded rows can contain arbitrary interference and the retained rows give $y=Hx+e$ for an unknown planar offset, $\|e\|_2\le B_0$. There is no prior on $x$. The sharp worst-case position error is $B_0/\sigma_{\min}(H)$ for full column rank and infinite otherwise. Least squares attains the finite bound. Opposite offsets along the least observable unit vector with norm equal to the bound can both produce zero readings. The excluded rows can be chosen identical. This proves necessity.

For a required tolerance, deleting longer prefixes cannot improve the smallest singular value. Thus one threshold on depth selects the largest possible number of concurrent secondary jobs. Equivalently, if the path ports are available as a set, the contaminating subsets are nested by inclusion. Test the distinct subsets and keep every job whose subset is contained in the largest feasible one. Full orientation inside the hidden tree does not enter this decision.

The arm uses a predicted level pose and measured mass, uses a weighted fit for the actual correction, and tests a nominal error budget. Its true residual often exceeds that budget. The count optimum holds in the linear design problem with arbitrary interference. It does not certify the whole closed-loop experiment or imply that motion on every excluded branch is inevitably harmful.
