# What can a robot learn in one handoff?

## 1. Use the required motion as an experiment

A loaded array must exchange support groups once. Can it learn its changed mechanics in that same motion, without probing again? In a model with masked contact forces, the answer depends on which neighbors move together. We give a graph criterion, a sharp count of motion profiles for large square grids, and a test of whether a particular future action requires knowing an unobserved spring. Two paired MuJoCo studies separate identification quality, future task success and positive mechanical work.

**Setting.** A simple candidate graph has one vertically driven tip per vertex, an independent unknown ground $a_i>0$ and unknown symmetric coupling $w_{ij}\ge0$ per edge. The elastic response is

$$
(Kx)_i=a_ix_i+\sum_{j\sim i} w_{ij}(x_i-x_j).
$$

The free plate is held at height $H>0$. Partition the tips into nonempty groups A and B, each able to balance the prescribed load. A holds while B rises from zero to $H$. Then B holds while A retracts to zero. In the ideal model each stroke is monotone and takes time $T$. Each tip travels exactly $H$, the least possible given its endpoints. No return stroke, extra hold or empty configuration is available. Discard all effort histories of the current holding group. All tip positions are known. During each free phase the ideal data are the elastic responses of the moving group. Known inertia and damping can be removed under the conditions in Section 5.

The main question is about the information in a prescribed path. It makes no time-optimality claim among arbitrary dynamic movements. A fast straight traverse can have the same travel and a different peak speed. The model also presupposes that each group can support the plate and that the motion is within actuator limits.

**Central distinction.** Stroke length and time do not determine what a support exchange reveals. On the tested arrays, reassigning the same profiles preserved every row and column histogram of commanded heights at every instant. All three assignments succeeded at the exchange. On the next lift without feedback they passed 0, 28 and 48 of the same 48 layouts. A new batch then asked which parts of the model could be left unresolved when the next target was known.

**How to read the evidence.** Sections 2–4 address prescribed positions, arbitrary positive interior spring parameters and complete free-side histories. The handoff at height $H$ is a geometry constraint. Sections 5–6 deliberately relax exact tracking and use finite windows. The simulator includes compliant contacts and an initial interval of parameter change. Its controller sees only a prior model, motor commands and kinematic feedback during the exchange. The theoretical ambiguities need not be exact in the simulator.

[Interactive replay](https://artificialzeng.github.io/KineTape/results/transfer.html?lang=en) · [Implementation and per-layout records](https://github.com/ArtificialZeng/KineTape/tree/main/transfer) · Research draft

## 2. An exact test on any candidate graph

Reverse descending histories in time, normalize by $H$ and parameterize both moving phases by $s\in[0,1]$. Write $p_i(0)=0$, $p_i(1)=1$. Let $C$ be the graph of edges crossing the partition and $G_A,G_B$ the two internal graphs. The readout of a free vertex is

$$
y_i(s)=a_i p_i(s)+c_i(p_i(s)-1)+\sum_{j\sim i,\ \mathrm{same}}w_{ij}(p_i(s)-p_j(s)),
\qquad c_i=\sum_{ij\in C}w_{ij}.
$$

Thus $y_i(1)=a_i$ and $y_i(0)=-c_i$ by continuity from the free side. We need no actual force reading at first contact. Equivalently recover the function coefficients from interior samples when the temporal basis has full column rank.

**Theorem 1.** For a fixed feasible partition and a finite family of continuous stroke functions, the noiseless parameter kernel is the direct sum of the following three spaces.

- Alternating circulations on $C$.
- Equilibrium stresses on $G_A$ and on $G_B$ with vertex coordinates given by the coefficients of their motion profiles relative to a common reference profile.

**Proof.** Equal histories force identical grounds and cross sums by the endpoint limits. For crossing edges the difference satisfies the unsigned incidence equations. Negating the B rows gives the usual signed incidence matrix, with cycle-space kernel. For each internal graph take a reference profile $p_*$ and a basis of the span of all $p_i-p_*$. Write $p_i=p_*+z_i^\top\phi$. Then the remaining indistinguishable edge perturbations $d$ satisfy

$$
\sum_{j\sim i,\ \mathrm{same}}d_{ij}(z_i-z_j)=0
$$

at each vertex. These are precisely the equilibrium stress equations, or the kernel of the transposed rigidity matrix. The equations separate and suffice by substitution. At any interior parameter point small perturbations in these directions remain physically admissible. At a boundary, sign restrictions can remove some directions.

**Realizability.** Any finite placement $z$ can be implemented, up to a common scaling, by monotone strokes. Take a smooth increasing clock $u$ flat at both ends, choose independent functions of $u$ vanishing at both ends, and use $u+\epsilon z_i^\top\phi(u)$. Bounded first derivatives permit small positive $\epsilon$. Thus when the cut is a forest, the minimum affine dimension of the profile family is the least placement dimension in which both internal graphs admit independent rigidity rows. Full rigidity of the graph is unnecessary.

**Discrete profile count.** If only $k$ distinct profiles are available, adjacent internal vertices with identical profiles hide their edge. A two-color internal cycle hides an alternating weight perturbation as well. Conversely, choose $k$ affinely independent profiles. After subtracting the ground and cross terms, each vertex can resolve the total incident weight to each other color since differences from its own color are linearly independent. In each two-color forest the leaf sum gives its only edge. Subtract and repeat. Thus the minimum profile count for a forest cut is the larger of the two internal acyclic chromatic numbers. This generalizes a known coloring and substitution argument to a transfer with erased holding channels.

**A permanent obstruction.** Suppose one square alternates A and B around the boundary. Add $\delta$ to two opposite edges and subtract $\delta$ from the other two. Every incident cross sum is unchanged. No timing choice within this transfer can see the difference. Repeating the same group split is equally uninformative. With several rich exchanges at unchanged stiffness, an edge becomes individually known if its endpoints ever move on the same side. Among the remaining edges all exchanges give the same residual cross sums. Thus only cycles of edges crossing every split remain invisible. The claim assumes that the internal edge equations in each exchange are injective.

## 3. Three profiles are necessary and sufficient for stable square grids

Use Euclidean spring coordinates and the joint time-$L^2$ norm of the observed forces. Uniform stability means a bounded inverse gain independent of side length, at fixed height and duration. We use an open $L\times L$ grid with all orthogonal edges allowed.

**Theorem 2.** With any feasible partition, two motion profiles per side cannot give uniform stability on growing grids. Three suffice with a suitable balanced partition. In fact, if all but $k$ sites use at most two profiles per side and $k=o(L^2)$, the least singular value is at most

$$
O\left(H\sqrt T\sqrt{(L+k)/L^2}\right).
$$

**Lower bound.** Remove the exceptional vertices and restrict weight perturbations to edges between remaining sites, with grounds fixed. Put $n=L^2$. The cut and the internal graph have $n-k$ vertices each, counting isolates, and together retain at least $2n-2L-4k$ edges. A same-profile internal edge is invisible. Otherwise both graphs are bipartite. A cycle in either already gives nonidentifiability by alternating weights. If both are forests, their combined number of components is at most $2L+2k$. Some component is a tree on at least $(n-k)/(L+k)$ vertices.

On such a tree with $m$ vertices, the unsigned incidence matrix has smallest singular value $O(m^{-1/2})$. Indeed, switch signs on one side. The square of the least singular value is the first positive graph Laplacian eigenvalue. Remove a centroid vertex. A largest remaining branch has size between $(m-1)/4$ and $m/2$ by degree four. The mean-subtracted indicator of this branch has energy one and squared norm of order $m$. This proves the bound by the Rayleigh quotient. For a cut tree the response is its incidence output times the per-site height difference to the carrier. For a two-profile internal tree it is the incidence output times the local difference of the two profiles. Each multiplier has norm at most $H\sqrt T$. The stated singular-value bound follows. This is a worst-case result. Two profiles can be injective on finite grids with long paths.

**Upper bound.** Use alternating two-column bands with single columns allowed on the outer sides, e.g. A BB AA BB AA B. The cut is a matching. In each internal band give a tip at row $r$ in column $j$ profile $(r+o_j)\bmod3$, with distinct offsets across each pair. A single column has an arbitrary offset. The two vertical neighbors have distinct colors. Across a vertical edge at least one endpoint sees the other color uniquely because the offset difference has a fixed nonzero sign modulo three along a band. Read that edge at that end. Subtract vertical contributions to recover each horizontal edge. Each cross sum has at most one term. The decoder has bounded spatial radius and bounded coefficient reuse. With a fixed well-conditioned temporal basis this bounds its Euclidean gain independently of $L$.

For a growing family, the bands intersect all four corner neighborhoods in the central-load regime, so the two hulls contain the projected center of mass. Equal commanded travel does not imply equal peak speed or equal positive work.

**A general stability criterion.** For bounded-degree graphs and a fixed finite family of affinely independent profiles, stability is equivalent to proper internal coloring plus a uniform bound on the size of every tree in the cut and all internal two-color subgraphs, with cycles excluded. Necessity follows from the same tree test with the degree bound replacing four. Sufficiency follows by projecting each time history onto a fixed finite basis, then solving bounded incidence systems with bounded reuse. Endpoint evaluation is performed only on that fixed span, where it is continuous in the time-integrated norm.

**Why four time coefficients arise.** Three distinct profiles and a constant give rank four in the local construction. Even with different local function spaces, rank at most three at each free tip cannot suffice on two consecutive ladder squares flanked by holding columns. Perturb the seven internal edges of these two squares with grounds fixed. At each of the six affected vertices all induced changes vanish at both stroke endpoints. The local space contains the constant and own profile with independent endpoint evaluations. At most one scalar degree of freedom per tip remains for the changes. Six equations cannot separate seven edge weights. This is a rank statement, not a count of raw sensor samples.

## 4. Learn only what the next task requires

**Theorem 3.** For the band schedule in Section 3, now allowing paired columns to have equal offsets, the only unresolved springs in ideal continuous data are horizontal edges whose endpoints have identical profiles. The elastic command $Kz$ for a future prescribed pose is identifiable exactly when $z_i=z_j$ on every such candidate edge, for a class with interior weights.

**Proof.** In a band with tied columns each horizontal edge contributes zero throughout. The vertical neighbors still have distinct colors and differ from the tip's own color. All vertical edges and cross edges remain recoverable, as do the grounds. Each tied weight is independently variable. Its perturbation changes the future command by

$$
\delta w_{ij}(z_i-z_j)(e_i-e_j).
$$

The condition is sufficient term by term, and varying a single edge proves necessity. Apply the test at all times for a trajectory with known inertial, damping and prescribed pressure terms. It applies to predicted commands along the specified reference. It does not guarantee identical off-reference dynamics.

**Executable witness.** On a 12 by 12 grid, change 60 tied links by 100 N/m each. All observed ideal histories stay equal. Raising only the corners to 18 mm requires the same elastic command. Move the upper-left target one site to the right and the commands differ by 1.8 N in maximum norm. Any controller predicting from the common history must incur at least 0.9 N error in one model. The local decoder explicitly rejects the latter target and identifies a separating edge.

**A planner for a specified delivery.** In the simulated delivery, new support tips are recruited from the B configuration, the other tips retract, and four designated tips raise the plate another 6 mm. For a same-band horizontal edge, the two endpoints have identical target histories exactly when their membership in the final group agrees. To protect the action, forbid a tied column pair if any row splits the requested support mask. This rule covers all candidate edges, including possibly absent ones.

We preserve the counts of the three offsets separately in each group. For a band and each choice of offsets, predict the sum of positive per-tip work using the old stiffness and the known discrete inertia and damping. While that band moves, all its neighbors in other bands are held at $H$. The nominal cost therefore separates across bands. A dynamic program stores the cheapest partial assignment for each triple of used offset counts. Discard choices exceeding the available counts and impose the desired information constraint. This finds the exact optimum of the finite nominal proxy. Actual work depends on the changed plant and control errors.

**A cost that cannot vanish.** If speed is bounded by $(1+r)H/T$, the normalized deficit $(1+r)s-p_i(s)$ is nondecreasing from zero to $r$. Any same-side relative displacement is bounded by $Hr$. Perturbing one internal edge shows that the least singular value is at most $Hr\sqrt{2T}$. A fully speed-saturated transfer cannot identify internal edges. There is no claim of information at zero physical cost.

The order in $r$ is attainable on the separated bands for $0<r\le1$. Use two independent smooth functions $q_j(u)=\cos(2\pi j u)-\cos(2\pi(j+2)u)$, $j=1,2$, orthogonal to affine functions on $[0,1]$. Assign the three colors the profiles $u$, $u+r q_1(u)/(24\pi)$ and $u+r q_2(u)/(24\pi)$. Their derivatives in $u$ lie in $[1-r/2,1+r/2]$. Use a shared smooth increasing clock from zero to one with endpoint derivatives zero and maximum derivative at most $(1+r)/(1+r/2)$, obtained by normalizing a plateau with sufficiently short smooth tapers. Projection in $du$ onto the two cosinusoidal differences recovers motion coefficients with gain $O(1/r)$, since the time change has bounded derivative. Subtract and recover the affine part. The bounded local inverse then gives gain $O(1/(Hr\sqrt T))$. This construction does not impose an acceleration cap.

## 5. Equal commanded travel, unequal information

A free rigid plate is supported in MuJoCo 4.2.0 by 81 or 144 vertical pads at 40 mm pitch. The plate has a mass of 0.70–1.15 kg with horizontal mass-center offsets within 18 mm per axis. Pads have mass 34 g and damping 8 N s/m. During the first 40 ms of the exchange, ground stiffnesses change by independent factors from 0.63 to 1.37, present links by 0.20 to 1.80. The topology stays fixed. Subsequent telemetry sees the changed plant. Each arm shares the underlying layout, change, target and noise draws within its seed.

Each half lasts 640 ms. Let $S$ be the quintic smoothstep $10s^3-15s^4+6s^5$ with its input clipped to $[0,1]$. For $k=0,1,2$ use

$$
p_k(s)=0.15S(s)+0.70S((s-0.10-0.23k)/0.235)+0.15S((s-0.82)/0.18).
$$

Profiles are strictly increasing inside the interval, with zero velocity and acceleration at the ends. Reverse them in the second half. They and the constant are linearly independent. On the first interval only the shared nonconstant part varies, forcing the coefficient sum and constant to vanish in a null combination. Successive burst starts then isolate each coefficient. Each column cycles through the three profiles. The separated assignment offsets neighboring columns within each band. The aligned assignment ties them. Shuffling permutes the offsets inside each support group. No profile counts change in any moving row or column, so the marginal position and velocity multisets, first spatial moments, clock and commanded stroke lengths are identical.

An integral position servo uses the old model and ideal feedback. Each moving row supplies 15 weighted 32 ms readings, extracted from motor commands and measured positions by discrete summation by parts. We add uniform errors within two micrometers to estimation positions and 10 mN to each effective effort reading. All arms fit the same sparse regularized linear model centered at the old parameters, with fixed ground and link scales of 45 and 80 N/m. The old topology, inertias, damping and payload properties are supplied. Model assembly and command computation take no simulated time.

**Evaluation.** After the exchange the robot recruits four new support positions and lifts from 12 to 18 mm in a 1.20 s open-loop test. At 1 ms resolution require height error at most 0.1 mm, tilt at most 0.1 degree, positive total support and commands within 45 N. Check the designated contact sets at exchange, recruitment, lift and hold endpoints. No retained channel may be in contact. Twenty-four arrays per size use seeds 73000–73047. All three timings passed every first exchange. The table shows complete passes and medians of subsequent per-trial peaks and existing-link RMSE.

| Timing and model | Pass | Height (mm) | Tilt (deg) | Link RMSE (N/m) |
|---|---:|---:|---:|---:|
| Aligned, estimated | 0/48 | 0.56801 | 0.32661 | 34.636 |
| Shuffled, estimated | 28/48 | 0.01831 | 0.00912 | 14.340 |
| Separated, estimated | 48/48 | 0.01106 | 0.00470 | 0.420 |
| Separated, unchanged | 0/48 | 2.62640 | 1.11754 | 74.281 |
| Separated, true | 48/48 | 0.00845 | 0.00097 | 0 |

The median paired ratio of realized positive work in the first exchange was 1.1234 versus aligned and 1.0230 versus shuffled. Actual tip paths differed slightly due to servo errors. Exact matching is a statement about the commanded motion. It does not extend to realized work.

## 6. Action accuracy can survive a large model error

A second study was fixed after seeing the work premium. It used new seeds 74000–74047, again 24 layouts per size. Each planner knows the next target before the exchange and minimizes the same nominal positive-work proxy within the matched offset counts. The only difference is the information constraint. Identical schedules reuse their trajectory. Positive work is the sum of positive motor force times signed tip increments over the first exchange. It is a mechanical quantity, with no claim about electrical efficiency.

| Constraint | Complete pass | Link RMSE (N/m) | Height (mm) | Total positive work (J) |
|---|---:|---:|---:|---:|
| Separate all pairs | 48/48 | 0.406 | 0.00990 | 79.718 |
| Protect next target | 48/48 | 17.679 | 0.01000 | 77.475 |
| Cost only | 0/48 | 35.017 | 0.68506 | 71.226 |

Error columns are medians of existing-link RMSE and peak delivery height error. The target-aware model has 43.5 times the median link error of the full design. Nevertheless the two met the same binary task criteria. They have no demonstrated statistical equivalence. The targeted design used less positive work in 44 pairs and the same in four, for a 2.81 percent aggregate reduction. The cost-only design saved more work but left task-relevant ambiguity in every layout.

**How far does the result transfer?** The target-aware plan left 563 present links synchronized across 44 layouts. The specified future path split none. For three alternative pre-generated support masks on each layout, 61 of 144 masks split at least one tied link. This is an analytical warning under ideal tracking. It is neither a measured failure rate nor a simulation of those alternatives. Small real tracking errors can carry weak additional information.

### Position relative to prior work

[Dual control reference generation](https://openreview.net/pdf/26dac1f6a711e87b97f468889ee8c2f41a1f907b.pdf) already targets task-relevant parameter excitation during execution. [Online robot identification](https://roahmlab.github.io/OnlineSafeSysID/) includes designed informative motions. The graph analysis uses standard [equilibrium stresses](https://www.csun.edu/~ctoth/Handbook/chap63.pdf) and [acyclic coloring for sparse Hessians](https://cscapes.cs.purdue.edu/pub/hessian-ijoc.pdf). The claims to examine here are the masked-transfer kernel, the two-profile obstruction over all grid partitions, the local three-profile inverse, and the exact task-dependent rule under matched motion histograms.

The dynamic evidence is limited to the specified simulator, tracking assumptions and task distribution. Unmodeled contact, actuator lag, sensor biases, arbitrary mid-stroke parameter drift and unknown topology are outside the guarantee. A physical trial should include execution latency and a matched adaptive feedback controller. These results have not undergone independent replication, peer review or an exhaustive priority assessment.
