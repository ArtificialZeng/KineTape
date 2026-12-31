# Which motions are identifiable after one loaded step?

This is a conditional derivation for review. It concerns a rigid payload rigidly attached at a known point on a learned arm. The analysis assumes exact empty-arm dynamics, no other external wrench, no changes in the drive law, known gravity and a rank-six spatial point Jacobian. This last assumption makes the map from a payload wrench to all motor efforts injective. It is needed where necessity is asserted. The load support is contained in a ball of radius R about the attachment. Load inertia below is about this marked point.

## 1. Bearing and starting give seven combinations

Use a frame fixed in the payload. Write m for mass, h for its first moment, J for its symmetric 3 by 3 rotational inertia, f for the acceleration of the attachment minus gravity, ω for angular velocity and α for angular acceleration. Subtract the known unloaded arm's inverse dynamics. The force and moment that the arm must provide at the attachment are

```text
F = m f + α × h + ω × (ω × h)
T = h × f + J α + ω × (J ω).
```

These expressions follow by integrating point accelerations with fixed body coordinates. At static support, gravity determines m and the two components of h perpendicular to gravity. In the first instant from rest ω is still zero. If α is nonzero and not parallel to gravity, α × h fixes the last component of h. Then the moment fixes J a, where a is the unit direction of α in the payload frame. We have learned 1 + 3 + 3 = 7 independent combinations. The remaining ambiguity is precisely a symmetric difference D with D a = 0. The controller solves the equivalent pair of stacked motor equations and checks for rank seven.

The initial torque is chosen before α is known. Each alternative with D a = 0 gives the same required torque at the measured acceleration. Positive definite total mass matrix implies the same forward acceleration. Hence the first motor response, as well as the static observation, is shared. A constructive twin is obtained by replacing every mass element by two half-elements translated by ±d a. The first moment stays fixed. Inertia changes by m d² (Id − aaᵀ).

## 2. The maximal continuous motion family

Suppose the feasible mass distributions allow small perturbations in every missing direction, for example positive definite centered second moment and strict support slack in the moment constraints below. **At a given state, all compatible loads agree on the required full wrench if and only if both ω and α lie in span(a).** Translational motion is unrestricted by this information test.

Sufficiency follows directly. For necessity write ω = w a + u with u perpendicular to a. The difference in moment is D α + ω × Dω. Its axial component is a · (u × Du). On the transverse plane D can be any small symmetric 2 by 2 matrix. If u is nonzero, one of these maps u to a nonparallel vector. Thus u must vanish. The remaining equality D α = 0 for every such D forces α to be axial as well. At singular configurations, a nonzero wrench difference could lie in a motor nullspace.

Over an interval starting at pickup this means the orientation takes the form Rot(a_world, φ(t)) R₀. Point goals still allow the turn angle to be chosen. The planner uses inverse kinematics to choose a compatible endpoint and iteratively projects each intermediate pose toward this rotation family. Feasibility of the position task and sufficient joint freedom are separate requirements. Restricting only the last orientation allows intermediate exposure to the unmeasured inertia. Finite differences of projected joint positions on a discrete grid need not satisfy the instantaneous condition exactly. We therefore evaluate every commanded row.

## 3. Sharp effort bounds on any proposed discrete path

Let c=h/m, M be the mass-normalized second moment, S=M−ccᵀ the centered moment. Then J/m=tr(M) Id−M. Work in orthonormal axes with a last. Knowing J a and c fixes the two-vector b and scalar t below.

```text
S = [ A   b ]          tr(A) = t
    [ bᵀ  s ]          tr(S) ≤ R² − ‖c‖² .
```

**Physical support.** A normalized moment pair (c,M) is realizable by nonnegative masses in the closed ball iff S is positive semidefinite and tr(M) ≤ R². Necessity follows from integration. For sufficiency factor the positive semidefinite moment matrix with first row [1,cᵀ] and lower block [c,M] as ZZᵀ. Let H=diag(−tr(M),1,1,1). The matrix ZᵀHZ has trace zero. It admits a unit vector with quadratic form zero, by combining extreme eigenvectors or using any vector for the zero matrix. Compress to its orthogonal complement, retaining trace zero, and continue. In that rotated factorization each nonzero column (r,x) satisfies ‖x‖²=r² tr(M). Assign weight r² at x/r. These at most four points realize the given moments and lie inside the ball. This construction allows ideal point masses and massless attachments.

**Optimizing one row.** A row's variable part is C:S in Frobenius notation. For an inertia coefficient B in the same frame use C=m(tr(B) Id−B). Write C with upper block L, off-diagonal l and last diagonal d. The Schur complement gives, for t>0,

```text
‖b‖²/t ≤ s ≤ R²−‖c‖²−t
A = bbᵀ/s + P,   P positive semidefinite,   tr(P)=t−‖b‖²/s .
```

At s=0 necessarily b=0 and the quotient is taken as zero. Let λ be the largest eigenvalue of L. Put all available trace of P on a top eigenvector. The sharp maximum is the maximum over this scalar interval of

```text
λt + 2 lᵀb + d s − γ/s,    γ = λ ‖b‖² − bᵀLb ≥ 0.
```

For d≥0 choose the upper endpoint. Otherwise clip √(γ/(−d)) to the interval. Negate the functional for the lower bound. The [implementation](bounds.py) covers positive t and positive upper endpoint and declines outside this domain. The functional offsets from the least-squares representative retain known m, c and J a, even if that representative is not itself physical.

**One command sequence for every compatible load.** For each row take the midpoint of its interval. The largest half-width over all motor-time pairs is the least achievable worst absolute nominal error. The lower bound is forced by a single widest row's two extremal loads. The midpoint attains the bound simultaneously because each individual interval contains every load's prediction. A common extremizer for every row is unnecessary. This statement permits arbitrary commands. The study also checks the midpoint peak against 350. A saturation constraint that clips a midpoint would require a separate constrained value.

The earlier prospective screen uses a looser bound. Each point at distance at most R contributes an inertia of Frobenius norm at most √2 times its mass times R². With minimum-norm fitting, the missing part is the orthogonal projection of the true inertia onto the nullspace, so its norm cannot be larger. Multiply √2 m R² by the largest row norm restricted to that nullspace. This assumes exact geometry and an exact empty model. Floating-point errors, noisy estimates and deviations from the nominal path are outside both bounds.

## 4. What is established

The pointwise result characterizes exact information in continuous time. The endpoint and projected plans may differ in the interior. For discrete plans the extremal computation checks all 1,900 planned ticks. The [physical witnesses](extremes.py) instantiate two disputed cases. The evidence is retrospective, numerically evaluated and separate from the predeclared screen. No interval arithmetic or closed-loop safety claim is made. A force bound does not bound actual endpoint drift.

Related work includes [inertial parameter identification](https://www.mdpi.com/2076-3417/11/9/4303), [ARMOUR](https://arxiv.org/abs/2301.13308), [online payload identification under bounded noise](https://arxiv.org/abs/2504.21486) and [data informativity](https://arxiv.org/abs/1908.00468). This note isolates the response after two exact loaded observations and the motion family that eliminates remaining inertia dependence. It does not establish priority or outperform hardware systems under their evaluation protocols.
