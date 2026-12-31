# Three unordered point clouds and ten simultaneous torque vectors

A conditional identifiability result for review. It comprises two different information counts. One concerns visual geometry in three dimensions. The other concerns inverse dynamics. The continuous experiments below the links in the [report](README.md) have additional assumptions.

## Geometry proposition

Consider a rooted, fixed-base tree of n moving links with one independent hinge per edge. Each hinge has a fixed screw in the home frame, driven by one port, with unknown signed scale. Absorb the sign in the axis direction and denote the positive scale by g. Port order is arbitrary. At home and at two other configurations, observe exactly **one generic material point on every moving link**, the same point across views, always visible. The clouds have no labels or tracks. Each can additionally contain any finite number of unlabelled distractors drawn from a continuous density conditional on the scene. Coordinates are 3D in a common fixed frame. The base displacement is known to be identity. The exact encoder values are supplied in port order.

Assume both excursions are nonzero with opposite signs at each port, and the magnitudes of the individual joint angles are below π/2. Absolute port excursion ratios are pairwise distinct. For generic point positions, gains and excitation values the three clouds determine the true correspondences, rooted edges, port assignment, axis lines and scales. Unobservable choices of local link coordinates are immaterial. This is a claim about the observation class and exact arithmetic. The code additionally limits individual angles to 1.25 rad and gains to [0.60,1.40].

**Two views do not suffice in general for this geometric problem.** Even with a single known match and a known nonzero angle below π, an axis giving that rotation can be rotated about the chord between the two observations, leaving both observations unchanged. There is no force information in this lower bound.

## Construction

For any previously identified link p let Hₚ(t) be the rigid displacement from home to time t. Start with the base. Map remaining observations in each view back by Hₚ(t)⁻¹. For every triple a, b, c in the three resulting sets, consider each unused port m with readings s, t. A genuine immediate child traces a circle about a fixed line in this parent-compensated frame.

Write C for the interior angle at c and B for the angle at b. Opposite excursions and the angle bound mean that the arc a to b avoiding c has length in radians g|s|. The arc a to c avoiding b has angle g|t|. The inscribed-angle theorem gives

```text
2 C / |s| = 2 B / |t| = g .
```

If the points are noncollinear, their circumcenter is unique and the normal fixes the axis up to sign. Let u = b−a, v = c−a. Choose the oriented unit direction d parallel to u×v times sign(s t (t−s)). With positive g this gives the correct sense of rotation. A point on the axis is

```text
o = a + ½ [u + cot(gs/2) d×u] .
```

The angular generator is gd and its linear part is −gd×o. This determines the entire displacement of the link, even though only one point was seen. Remove that point's three sightings and the port, extend the tree, and continue. At every unfinished stage at least one actual child of a known node remains.

## Why the equality eliminates accidental edges

Fix the true tree and any correct, ancestor-closed partial discovery. There are finitely many candidate triples and assignments over all such partial trees.

1. If a triple draws from distinct material points or clutter, some sighting occurs only once. Conditional on the other two and the motion, it can vary in three dimensions. The ratio of the two triangle angles is nonconstant on any open set. The exceptional equality therefore has measure zero. Degenerate triples do not pass the test.
2. If all three sightings come from the same remaining link j, consider the path from p to j. A false candidate for unused port m has some other joint l on this path. Indeed, if m were the only edge, the link would be the immediate child, since the parent of an already identified non-base node was identified earlier.

For clarity, first choose the absolute excursion ratios to be distinct rationals, with |s|/|t| = P/Q at port m. A necessary condition for the proposed equality is

```text
T_Q(cos(2 C)) − T_P(cos(2 B)) = 0 ,
```

where T is the Chebyshev polynomial. Both doubled-angle cosines are rational functions of the point coordinates, by cos(2 C) = 2 cos²(C)−1. Clear the squared-length denominators to get a real analytic expression in gains and point positions, defined even across collinearities. It is not identically zero. Set every path gain except l to zero as an analytic witness, and take a generic point off l's axis. The compensated motion now consists of a single hinge, potentially with reversed sense. The two terms become cos(Q gₗ |sₗ|) and cos(P gₗ |tₗ|). The distinct ratios make these functions different for some arbitrarily small positive gₗ. This witness may lie outside the operating gain interval. Analyticity of the cleared expression rules out an identity on any open gain interval. The false equality consequently has measure zero.

For general excitation pairs, on the open set of nondegenerate triangles and fixed encoder signs the original angle relation is real analytic. If it vanished on any open set of gains, positions and excursions, that set would contain fixed excursions with distinct rational ratios and an open set of gains and positions. This contradicts the previous argument. Real analytic zero sets of nonidentities on each connected component are null. Thus the claim holds jointly for generic excitation and geometry. This step does not assert that every servo-generated trajectory samples such a distribution.

Taking a finite union proves that almost surely only true immediate-child triples satisfy the exact test. Any one can be selected next. Induction completes the recovery. A coupled joint, missing landmark, point on its own axis, duplicate port code, structured false track or poor conditioning can break the construction. In particular the numerical greedy choice among approximate matches is not a certificate under sensor noise.

## Composition with the dynamics count

After the screws are recovered, generic simultaneous state, acceleration and torque vectors determine the entire inverse dynamics function in ten measurements under the [specified inertial and motor model](../glide/THEORY.md). Two non-home configurations from the ten can supply the moving clouds. The strict opposite-excursion conditions restrict to a nonempty open set, which preserves generic full rank. Home only supplies a cloud. Thus one point per link in three unordered views, plus ten full-state effort vectors, suffice for both tasks under the combined hypotheses.

The [rank-55 six-hinge witness](../glide/witness.py) still rules out a uniform nine-vector result for complete inverse dynamics, since at a specified configuration these visual point positions do not depend on the mass perturbations used there. This does not prove three views necessary if one also uses torque information to identify geometry. It also does not assert that every requested trajectory needs ten snapshots.

## Prior art and boundaries

[Circle-point calibration](https://journals.pan.pl/Content/90223/PDF/Journal10178-VolumeXXI%20Issue1_09.pdf) uses rotational trajectories to recover axes. [Body-schema discovery](https://arxiv.org/abs/2402.18675) is an established research direction. Our argument addresses the joint correspondence, parent, port and scale problem with simultaneous movement and independent distractors under explicit assumptions. It is an internal derivation without an independent novelty or correctness assessment.
