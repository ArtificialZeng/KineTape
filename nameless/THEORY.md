# Three partial views with unknown correspondences and unknown bodies

Consider n moving rigid links in a common, fixed Euclidean sensor frame. Each carries six generic, initially unknown material points. Each cloud contains four points per link. Each material point appears twice, so each link has three disjoint pairs A, B, C with views AB, AC, BC. Only the union of the points in each view is given. Pair names, link membership, intralink positions, ordering and motion are unknown. No clutter or missed points beyond this pattern is allowed.

Use Tᵢˢᵗ for the true rigid map taking link i from view s to view t. Assume

1. Different links have different maps for each pair of views.
2. For all triples except i = j = k, the two routes Tⱼ⁰² and Tₖ¹² Tᵢ⁰¹ are different maps.

These are conditions on the motions, independent of the marker positions. They hold generically for independently excitable joint trees with free choice of the second and third configurations near home. For the second condition, setting view 2 to home distinguishes i and k if they differ. Setting view 1 to home distinguishes j and k if they differ. A joint on the separating path can move one link relative to the other. Thus the analytic equalities are nonidentities. A constrained excitation schedule may need its own check.

## Proposition

In exact arithmetic under these hypotheses, outside a measure-zero set of point locations the clouds determine the material correspondences, the partition into links, all six-point shapes and the rigid maps relative to view 0, up to renaming. This includes the orientation of every pair. A two-view overlap of two points alone leaves a continuous twist for unconstrained rigid registration.

**Segment matching.** Within each view form the lengths of every segment, including segments across links. The only lengths repeated across views generically are those of pairs with both material points common to the two views and attached to the same link. If a material endpoint differs, varying that point alone disproves the polynomial equality of squared lengths. For the same two points on different links, equality for all independent endpoint locations would imply the same rigid map on both links. Hypothesis 1 excludes this. This gives n unoriented segments in each of the three overlaps.

**Joining segments.** Pick A from link i, B from j, C from k. Give each segment an arbitrary order in its first view. Try both orders in its second view. Each of these eight choices defines all 15 squared distances of the proposed six-point shape. A true match has a positive semidefinite centered Gram matrix of rank at most three.

Here is a polynomial obstruction to every false choice. Denote the first and second endpoints of A in view 0 by a and a′, and those of B by b and b′. Let c be the first point of C in view 1. The proposed distances define a four-vector Gram matrix with origin a, using vectors to b, a′, b′, c. For instance its (b,c) entry is

```text
h = (d²(a,b) + d²(a,c) − d²(b,c)) / 2.
```

Specialize the independent marker variables so that a = b = x in view 0, with a′ − x and b′ − x linearly independent. Coincidence is only a polynomial witness. It need not occur in the experiment. The first row becomes (0,0,0,h), and the determinant is −h² times the strictly positive two-vector Gram determinant of a′ − x and b′ − x.

* With an A or B flip, the distance to c on that side uses the freely variable other endpoint in the later view. With a C flip, the distance on the second side uses the freely variable second endpoint of C. One can therefore make h nonzero, preserving linear independence.
* Without flips, the two distances to c compare Tₖ¹² Tᵢ⁰¹ x and Tⱼ⁰² x to a common point in view 2. Unless all links agree, hypothesis 2 lets us choose x so these two positions differ, then place the common point off their perpendicular bisector.

In either false case the determinant polynomial is nonzero at some specialization. Its zero set has measure zero. A Euclidean realization in three dimensions would require determinant zero. There are finitely many false choices, so almost surely only the true triples with the correct flips remain.

**Recovering poses.** Double centering the squared distances and factoring the Gram matrix yields the shape up to an orthogonal transform and translation. Each generic quadruple spans 3D. Align the first quadruple to view 0, allowing one global reflection in choosing shape coordinates. Each other quadruple now specifies a unique proper rigid motion. This proves the proposition.

## From point identity to physical predictions

The [screw incidence test](../stranger/THEORY.md) compares each pair's relative motion to the two measured excursions of each port. The [gravity reduction](../moment/THEORY.md) uses those recovered screws and three simultaneous static effort vectors. These steps additionally require the corresponding excitation, branch and rank conditions. In particular the geometric proposition alone says nothing about the conditioning of the motor law or how the robot gets to a requested configuration.

## Bounded noise and implementation

For Euclidean point errors bounded by ρ, a length changes by at most 2ρ. Hence two observations of a true segment differ by at most 4ρ. The code uses this necessary test and solves exact cover of all observations by matched segments. For each proposed triple write D for measured squared distances and H for centering. Each entry of D differs from its noiseless value by at most 2ρ(2√D + 2ρ), entrywise. The experiment uses the looser 4ρ in both places. The centered Gram perturbation has Frobenius norm at most half the Frobenius norm of that entrywise envelope, since H is an orthogonal projector. Discard a triple only if the distance of −HDH/2 to the positive semidefinite rank-at-most-three set exceeds that bound plus numerical slack. The distance is the norm of all eigenvalues except the three largest positive ones. Solve another exact cover over the segments.

A unique surviving cover at both stages identifies the discrete correspondence under the stated visibility and noise model in exact arithmetic. Multiple covers may include impossible triples. Stopping early can be conservative. Finite precision, the empirical pose tolerance sweep and nonlinear tree fit give no rigorous end-to-end guarantee. The second stage tests 8n³ assignments after segment matching. Exact cover can be exponential. Special marker symmetries, coincident motions, near-coplanarity and weak gravity excitation all matter.

## Prior work

[Multi-scan mini-loops](https://arxiv.org/abs/1904.03941) already exploit cycles of sparse matches to constrain rigid poses. [Boutin and Kemper](https://www.math.cit.tum.de/fileadmin/w00ccg/algebra/people/kemper/Boutin.Kemper.pdf) analyze generic recovery from unlabeled distances. The question here concerns mixtures of moving bodies, initially unknown matches, and a specific partial visibility pattern, followed by motor and gravity inference. This argument is a project derivation without independent review or a priority claim.
