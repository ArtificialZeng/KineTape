# How many simultaneous torque observations does one branch need?

**Proposed theorem for review.** Use the [fixed-base inverse-dynamics oracle](../glide/THEORY.md) with independent revolute joints, generic spatial axes, known geometry, nonzero fixed gravity, general rigid inertias and independent diagonal rotor, viscous and known-zero spring terms. A query specifies positions, velocities and accelerations of all ports in an open domain and returns the simultaneous torque vector. All statements here are exact. The geometry may be recovered separately or using the [three clouds](THEORY.md) at home and two of the queries.

Delete the fixed base. Let m be the number of moving links in one remaining connected component, including **all** its side branches. Then the dimension of its full inverse-dynamics function space and the minimum number of simultaneous observations to identify that function generically are

```text
D(m) = 10m − 5
K(m) = ceil(D(m)/m) = 10 − floor(5/m).
```

| Moving links in component | 1 | 2 | 3 | 4 | 5 | 6 | >6 |
|---|---:|---:|---:|---:|---:|---:|---:|
| Independent coefficients | 5 | 15 | 25 | 35 | 45 | 55 | 10m−5 |
| Simultaneous observations | 5 | 8 | 9 | 9 | 9 | 10 | 10 |
| Rooted shapes checked exactly | 1 | 1 | 2 | 4 | 9 | 20 | by induction |

For any nonempty set of components, the answer for their complete functions is the **maximum** of these counts. Total scalar readings still grow with port count. This is a result about exact state queries, without the intervening trajectory. It is not a sample complexity guarantee for noisy feedback, nor a lower bound for executing one chosen action.

## Proof

**1. The dimension adds at a leaf.** Project the linear space of whole-tree effort functions onto just the new leaf's motor. This image comes entirely from the leaf block. Its dimension is at most ten by the three independent on-axis masses argument. The kernel of this projection consists precisely of the smaller tree's effort functions, padded with a zero leaf row. One inclusion follows by zeroing the new block. For the other, any signed block with zero leaf function transfers to the parent by the [energy argument](../glide/THEORY.md). Thus dimension increases by the dimension of that scalar image.

With a single hinge attached to a fixed base, the entire response is a linear combination of its acceleration, velocity, displacement, cosine and sine of the joint angle. Its moment of inertia and its rotor multiply the same acceleration. This gives at most five. The exact one- and two-link examples below have ranks 5 and 15. Consequently the second hinge's own scalar image must have dimension ten in the two-link example. For any non-root leaf, freeze every joint except the leaf and its immediate moving parent at home, with zero velocity and acceleration. The two-hinge example can be realized on these two edges, so the image has dimension at least ten generically. The nonzero minor persists outside an analytic null set in geometry. Each of the finitely many leaf removals is generic simultaneously. Induction gives D(m).

**2. Lower bound.** Each query supplies at most m independent scalar constraints on this component. Below K(m) there is a nonzero perturbation of its effort *function* that preserves all answers. The signed argument applies to physical systems by taking a sufficiently small perturbation about interior positive masses at the interpolation nodes and positive motor terms. On a fixed deterministic adaptive transcript the queries remain the same by induction. Other components cannot observe this perturbation.

**3. Why the integer ceiling is actually attainable.** Dimension alone would not suffice. Rows in a simultaneous vector share a state. For m from 1 to 5 we give a finite exact rank witness for every rooted shape. The executable [enumerator](count.py) visits every parent-before-child array with a single root. Recursively sorting the child signatures is a complete invariant by rooted-tree induction. Every rooted tree admits such an ordering. For each representative, take the first m axes and centers of the [rational example](../glide/witness.py), rotate each by integer quarter turns and use integer velocities and accelerations. Rescale the spring columns by a common nonzero constant. Using exact fractions, propagate point derivatives only through the ancestors of each body. Gaussian elimination gives rank D(m) at K(m) states in [every case](data/ranks.json). This is an existence proof. Searching for a working seed is allowed. No approximation, timing or statistical test enters this part.

The resulting minor is nonzero and real analytic in axes, centers, gains and states. Therefore for generic geometry, generic batches in any open domain, including sufficiently small opposite excursions at two states, achieve the upper bound. For m≥6, K(m)=10. The [leaf elimination proof](../glide/THEORY.md) works for arbitrarily many bodies. The 20 six-link witnesses are additional checks at this transition.

**4. Combining components.** The base is fixed. No coupling term connects two distinct root subtrees. The kinetic and potential energies are sums over these components. With diagonal drives the inverse dynamics factors exactly. A common batch of length max K supplies enough generic observations on each component, and a smaller batch fails on the largest required component. A point task on one component can ignore the motion of the others if they may move passively and cannot collide, couple or disturb the base. A side branch attached to a moving ancestor cannot in general be ignored this way.

## Distinctions and falsifiers

* The formula is a generic spatial result. A root hinge parallel to gravity loses both gravity columns. A planar chain can require fewer samples. An arbitrary feedback trajectory can be uninformative indefinitely. No count here is used as a lookup table by the controller.
* The [paired experiment](paired.py) changes the target component on identical prefixes. It checks only the requested continuation. Matching 5, 8 and 10 does not prove minimality of these individual reaches. The count theorem came **after** those trials. Its independent content is the exact arithmetic and the argument for all sizes.
* Previous work on [inertial regrouping](https://coecsl.ece.illinois.edu/ME446/Labs/GAUTIER_KHALIL.pdf), [inertia transfers](https://arxiv.org/abs/1711.03896) and [data informativity](https://arxiv.org/abs/1908.00468) is relevant. The question here is whether a shared batch attains the scalar dimension bound for each rooted shape under the stated drive model. We make no priority claim.

Run `python -m orbit.count` at the repository root to regenerate the 37 records. The six-hinge witness from the previous version remains the default of `python -m glide.witness`.
