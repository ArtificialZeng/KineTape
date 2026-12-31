# What can still be done with a missing inertia entry?

This is a continuous-time research argument. It has two parts. First, under regularity assumptions, the set of reachable **joint configurations** with common open-loop commands can become complete while the inverse dynamics is still ambiguous. Second, a bound on travel can change exactly how much more information is needed, even with identical measurements and goal. The observation protocol in Part I is ideal. It differs from [two consecutive simulated ticks](../lift/protocol.md).

## I. Common paths on a jointed mechanism

Let U be a connected open region of configurations of a fully driven mechanism. Geometry and unloaded inverse dynamics are known, for instance after successful identification. There are k independent unknown rigid loads at known mounts. Denote the body angular velocity map at mount i by Aᵢ(q), and stack these maps as A. Require rank 3k everywhere in U. The equations have a nonsingular mass matrix. Assume exact measurements, uniform nonzero gravity, no contacts or unmodeled forces, and no duration or effort limit. U can exclude collisions and joint limits, provided these exclusions are known and common to all alternatives. Orientations and body frames are known functions of q.

For load i suppose mass and first moment are known. For its remaining feasible inertias in mount axes write

```text
Kᵢ = intersection over feasible pairs J,J' of ker(J − J').
```

**Common-path criterion.** Starting at rest, a piecewise smooth prescribed joint path with continuous velocity requires the same commands for every alternative exactly when all its body angular velocities satisfy ωᵢ ∈ Kᵢ throughout. Here we require one trajectory and one command history, with no feedback. Different hidden-dependent transients that meet only at the end are outside the statement.

Indeed, take any feasible difference D of one load's inertias. Forces are unchanged. Its extra moment in that frame is

```text
D ω' + ω × D ω = Rᵀ d(R D ω)/dt
```

where R maps mount to world. This follows by differentiating, with R' = R[ω]×. Equality of motor commands makes the extra moment vanish by injectivity of Aᵀ. Thus the world vector R D ω is constant. It starts at zero. Conversely D ω = 0 along a path implies zero extra moment. Full actuation and uniqueness of forward evolution give the common path. This criterion is along a trajectory from rest, not a test at an arbitrary moving state.

**Reachable endpoints.** If every Kᵢ has dimension ≥2, every pair of configurations in U can be connected by such a trajectory, starting and ending at rest. A zero-dimensional kernel freezes orientation. A one-dimensional kernel allows rotation only in one body-axis subgroup, which excludes some arbitrarily nearby configurations by the rank assumption.

Here is a constructive local proof for the positive case.

1. The stacked orientation map to SO(3)ᵏ is a submersion. By local coordinates, in a neighborhood one can specify the k orientations and the remaining independent coordinates separately. No assumption that the wrist and forearm decouple is needed.
2. In one mount choose a unit n normal to a plane inside K. For a small relative target R, choose the shortest turn H sending n to Rn, with H = I for Rn = n. Its axis lies in the plane. Then HᵀR is a rotation about n by some small signed angle θ. The loop constructed in Part II implements precisely this remaining turn with angular velocity always in the plane. Its length tends to zero with θ. Reverse n for a negative angle.
3. Do this in each factor and interpolate remaining local coordinates. For sufficiently close endpoints all the motions stay inside the chart since their lengths tend to zero. Reparameterize each segment to start and stop with zero speed and acceleration. Every equivalence class under these reversible motions is open. Connectedness gives a single class. This proves existence of a finite concatenation, with no estimate of the number of charts.

This is also a bracket-generating distribution. Lifts of two constant independent body rates at one factor have a bracket projecting to their cross product at that factor and zero at the others. The kernel of A is already allowed. This recovers the conclusion by the classical [Chow–Rashevsky theorem](https://math.univ-cotedazur.fr/u/rifford/Papiers_en_ligne/COURSE_CMM.pdf). With a uniform positive static torque margin along a chosen compact path, slowing down suffices for smooth velocity and acceleration terms vanishing at rest. It cannot remove a gravity overload.

## How to obtain these kernels

Require the stacked 6k by d mount Jacobian B, mapping joint rates to local marker linear and angular velocities, to have full row rank **at the query posture**. This stronger hypothesis requires d ≥ 6k. The k loads have positive mass and positive definite central second moments. No pre-specified relation ties their inertias. A static effort vector at this posture and simultaneous acceleration queries at that same rest state are supplied. A query chooses excess effort p and returns all d entries of a = M⁻¹p for the unknown loaded mass matrix M. This is an ideal instantaneous response oracle. Equivalently an ideal impulse and opposite impulse at fixed position give a measured velocity jump and return to rest. Finite physical pulses generally move the arm.

For static data subtract the unloaded holding effort and solve Bᵀ for the unique mount wrenches. At mount i they equal (m g, h × g) for gravity compensation g in local axes, mass m and first moment h. Thus m and h perpendicular to g are known. For each query subtract the known empty mass term M₀a from p. Solving Bᵀ again gives, with (v,u) the mount block of Ba,

```text
f = m v + u × h
τ = h × v + J u .
```

Here v and u are linear and angular accelerations. A nonvertical first u fixes the remaining component of h, then the second equation gives J u. Two independent responses give the inertia action on a plane. For any fixed physical system, independent draws of p with a density produce nonvertical, independent directions simultaneously on all finitely many mounts with probability one. Each Aᵢ M⁻¹ has rank three. These are vector queries, whose width grows with d. They are not a constant scalar sensing cost.

**Two versus three.** After two such queries all compatible inertia differences have form λᵢ nᵢ nᵢᵀ, where nᵢ is a unit normal to the measured plane. Small changes are feasible by interiority. They preserve both responses, even for adaptive second inputs, since they annihilate the measured directions and the mass matrix remains invertible. Thus Kᵢ is the measured plane. Part I gives all configurations of U. Yet a requested rest acceleration with angular component nᵢ has different required effort. A third independent response recovers the full inertia at every mount. One response leaves all small symmetric differences annihilating u and hence at most a line at each mount.

Even choosing the first input for a known goal cannot guarantee all goals. Fix a required nonidentity orientation change of one mount, keeping its static data fixed. If u = 0, all small inertia differences at that mount remain. Otherwise the derivative of its response under an inertia perturbation D there is

```text
δu = −Aᵢ M⁻¹ Aᵢᵀ D u .
```

The matrix is positive definite and symmetric D can send a nonzero u to any vector. A small feasible perturbation makes the response nonparallel to the required axis. After that reading its remaining compatible inertias still confine common rotations to the measured axis. This gives the worst-case one-query obstruction. These lower bounds concern the declared rest interface. They do not include moving-state measurements or the information supplied by an actual feedback controller.

## II. A sharp price for stopping early

Consider one orientation after two readings. Its inertia is J₀ + λnnᵀ, with |λ| ≤ r and r > 0 measured from the middle of the interval. A supremum over the closure is sufficient. Assume unrestricted orientation control and a desired relative rotation about n of principal angle θ ∈ [0,π]. All angles below are in radians. Define angular travel L and axial travel X by

```text
L = ∫ ‖ω‖ dt                  X = ∫ |n · ω| dt .
```

The integral of the smallest worst-case angular momentum error along the prescribed path is rX. The two endpoint momenta are separated by twice that instantaneous radius. The midpoint attains it everywhere. For a travel cap C ≥ θ we obtain

```text
d(θ) = √(θ(4π − θ))
min X = max(0, (d(θ)² − C²) / (4π − 2θ)).
```

Consequently an exact common path exists iff C ≥ d(θ). For θ ≤ C < d(θ) the present information is insufficient. One more independent rest response permits the direct turn of length θ. For C < θ no number of readings will suffice. A jointed arm inherits the lower bound for each regular mount. A finite-budget upper bound needs a feasible joint lift. Part I supplies unconstrained connectivity only.

### Lower bound for a horizontal turn

Call a path horizontal when n · ω = 0. The horizontal distance below is a special case of classical sub-Riemannian geometry on SO(3), see [Boscain and Rossi](https://arxiv.org/abs/0709.3997) and [Berestovskii and Zubareva](https://arxiv.org/abs/1411.4718). We give a short derivation to specify the angular units and both lifts.

Parameterize a horizontal path of length L at constant speed on [0,1]. Its unit quaternion lift z from identity has speed L/2. Regard quaternions as two complex coordinates with multiplication by i given by right multiplication by the pure unit quaternion n. The tangent z' is orthogonal in real coordinates to z and zn. Therefore the Hermitian inner product ⟨z,z'⟩ vanishes. The endpoint is z(0) exp(iδ) for δ equal to θ/2 or θ/2 + π. A negative angle has the same cost by reversal and left translation.

Set y(t) = z(t) exp(−iδt). This is periodic, with ∫‖y'‖² = L²/4 + δ² and ∫Im⟨y,y'⟩ = −δ, taking the inner product linear in its second slot. For every integer frequency j, (2πj)² ≥ −2π(2πj). Sum against the squared Fourier coefficients of y. Parseval gives L²/4 + δ² ≥ 2πδ. Of the two lifts the smaller bound for 0 ≤ θ ≤ π is L² ≥ θ(4π − θ). Constant paths follow directly.

### Lower bound and attainment with nonzero axial travel

Let b(t) be the integral of n · ω to time t. Remove this spin by right multiplying R(t) by exp(−b(t)[n]×). Its rate is horizontal, with magnitude equal to the transverse speed of the original. Let its length be H. The remaining principal angle is at least θ − X by the circle triangle inequality. For X ≤ θ, monotonicity and the integral triangle inequality give

```text
L² ≥ H² + X² ≥ d(θ − X)² + X² = d(θ)² − (4π − 2θ)X .
```

X > θ already exceeds the claimed minimum. To attain it let x be the stated minimum, β = θ − x, h = d(β), k = 2π − θ. Take any unit e perpendicular to n. With exp(v) denoting rotation by vector v, use

```text
R(s) = exp(s [h e + (k + x)n]) exp(−s k n),     0 ≤ s ≤ 1 .
```

The first factor makes a full 2π turn, so R(1) is the target. The body rate per unit s is h exp(s k n)e + x n. Thus X = x and L² = h² + x². A smooth monotone clock with stationary ends preserves both integrals. This construction includes the horizontal equality case x = 0 and the direct turn x = θ. For x > 0 it is a **nominal** optimizer of momentum ambiguity. Common exact commands are then impossible under this cap.

### A consequence for torque tolerances

For duration T with rest at both ends, the minimax peak moment error E along any prescribed path is at least the maximum of r |(n · ω)'|. This follows by projecting the missing moment onto n. Hence |n · ω(t)| ≤ (E/r) min(t,T−t), giving

```text
E ≥ 4 r min X / T² .
```

The moment bound can rule out nominal tolerances. It need not be tight for mixed turns and is not a bound on actual terminal drift. It refers to the load moment, not to one motor. The integrated momentum frontier and the zero-error stopping decision are sharp.

## Relation to prior work

[Data informativity](https://arxiv.org/abs/1908.00468) studies whether observations suffice for a task despite incomplete identification. [Robot payload estimation](https://www.diag.uniroma1.it/~labrob/pub/papers/IROS17_PayloadEstimation_2199.pdf) studies recovering load parameters from joint data. The geometric distance and bracket principle above are established results. The contribution proposed for review is their connection to the common kernel of physical inertia differences, the simultaneous query count on a regular mechanism and the exact tradeoff between allowable travel and integrated momentum ambiguity. This is an internal derivation. There is no priority, independent certification or hardware claim.
