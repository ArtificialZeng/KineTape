# When can a robot ignore the order of its joints?

[Controller](policy.py) · [Order solver](peel.py) · [Sensitivity](envelope.py) · [Replanning](robust.py) · [Experiments](README.md)

## Scope and precedents

Assume a fixed-base tree with independent scalar coordinates and constant screw transmissions. A single rigid payload attaches to a link. Its mass is positive and its central inertia is positive definite. The mechanism, unknown diagonal armature, encoder convention and servo law are otherwise unchanged. Contact forces, geared coupling between ports, changing stiffness and flexible links would need new analysis.

[Robot morphology discovery from proprioception](https://pubmed.ncbi.nlm.nih.gov/38091427/) already includes topology and kinematic description. [Inertial observability](https://arxiv.org/abs/1711.03896) gives important limits on individually identifiable parameters. The greedy exchange principle here has a classical [antimatroid scheduling precedent](https://research.utwente.nl/en/publications/an-algorithmic-characterization-of-antimatroids/). The [earlier tree solver](../plumb/tree.py) already uses vanishing derivatives. The questions here concern the carrier path, the exact ambiguity left by those tests and its consequences for a particular action. We make no priority claim.

## Which drives carry the object?

Write $M^A,M^B$ for motor inertia at a common reference, empty and loaded, and $G=M^B-M^A$. With $p_i,w_i$ the linear velocity of the cargo center and angular velocity per unit port speed,

$$
G_{ii}=m\lVert p_i\rVert^2+w_i^\top I w_i .
$$

Precisely the ancestors of the attachment, including its own moving link, have a nonzero twist there. Positive definiteness gives the carrier set by the positive diagonal. This is an ideal statement. The code uses an empirical threshold after [relative gain recovery](../tare/TWO.md). A point mass on a rotation axis could defeat that test without central inertia.

## What can the derivatives rule out?

Let $S$ be the unplaced carrier axes. Set

$$
D_{ijk}=\max_{a\in\{A,B\}}|\partial_k M^a_{ij}|,\qquad
c(k,S)=\max_{i,j\in S}D_{ijk}.
$$

If $S$ is a true suffix and $k$ its first axis, then $c(k,S)=0$. With earlier rates set to zero, changing $q_k$ rigidly transforms every body contributing to the kinetic energy of these rates, including the velocities induced by $k$ itself. The energy and therefore its coefficient matrix stay unchanged. Branches upstream of the suffix contribute zero. The argument applies in either load condition.

For a sequence $\pi$ let $V(\pi)$ be the largest cost paid by removing its axes in order. Under a simultaneous absolute entry error bound $\epsilon$ and correct support the true sequence satisfies $V\le\epsilon$. This necessary test can leave physically unrealizable orders. A measured floor does not supply an upper error bound.

**Adjacent witnesses.** In exact data the true order is unique under these tests exactly when every consecutive $k,j$ has some $l$ in the suffix starting at $k$ with $D_{klj}>0$. Indeed $c(j,S_k)$ can only see nonzero terms involving $k$ by suffix invariance and symmetry. Without one, swapping the neighbors is admissible. With all witnesses, consider the first divergence of any competitor. Its proposed later axis still has its true immediate predecessor and the full witnessing suffix present. It fails. With estimation error at most $\epsilon$, true witnesses exceeding $2\epsilon$ suffice.

**Minimax and the second order.** At any threshold call an axis eligible if its cost is within threshold. Eligibility persists as others are removed. In any feasible completion a currently eligible axis can move to the front by adjacent exchanges. The axes it passes can only get cheaper. Thus picking a least-cost axis at each step attains the smallest possible $V$, denoted $b$. In the greedy trace let $s$ be the smallest second cost across steps having at least two choices. The best *different* sequence has cost $\max(b,s)$. Any different first choice pays at least the corresponding second cost. At a step realizing $s$, exchange that alternative forward in the greedy completion at threshold $\max(b,s)$. Ties can give two optima. A dense implementation costs $O(n^4)$ for one order, compared with enumerating subsets in the old squared-cost recurrence. The criteria differ.

**Every pair, without enumerating orders.** To find all thresholds $C_{ij}=\min_{\pi:i\prec j}V(\pi)$ for one column $j$, leave $j$ in place and remove the cheapest other axis repeatedly. Start at level $b$ and raise it to the running maximum cost. Record that level for each removed $i$. A feasible unconstrained order exists at that level, so the chosen prefix can be exchanged to its front. Conversely, if $i$ could precede $j$ at any lower level at least $b$, prior removals at that level preserve this possibility until $i$ has gone. At the first cost increase beyond that level, no continuation starting with a non-$j$ axis exists. This proves equality. All columns cost $O(n^5)$ here.

A pair is ambiguous when both entries are within threshold. This graph does not fully specify the feasible permutations. For example $D_{012}=D_{102}=1$ with all other entries zero allows either direction of every pair at threshold zero but rules out starting with 2.

## When does ambiguity matter to motion?

Fix each port's home screw and a motor destination $q$. Let $T_i=\exp(q_i\widehat S_i)$ be its rigid transform, using the cargo center as home origin. For a nonempty set of suffix-feasible permutations, **the product pose is identical for all feasible orders if and only if every ambiguous pair commutes at this destination**.

To see this, transform one feasible order into any other. Move the target's next axis left until the prefixes agree, then repeat. At every adjacent swap the moving axis is eligible since it was already eligible at the shorter common prefix. Each inverted pair crosses exactly once and each intermediate order is feasible. Commuting ambiguous pairs therefore suffice. Conversely, if both directions occur, some adjacent exchange along this route swaps that very pair. Equal products on the two sides imply $T_iT_j=T_jT_i$ by cancelling the common prefix and suffix. This is exact for the full pose. It need not hold for just one task coordinate, independently refitted geometries, or a target that also changes with the order.

Two slides always commute. For any pair, setting one travel to zero suffices. Consequently an independent set of the ambiguity graph gives a sufficient choice of moving ports. The [stress test](ROBUST.md) searches maximal such sets with at least six ports. Other solutions can exist. Even with a common endpoint the target depends on the pickup pose and incoming velocity. The controller evaluates that target separately for every retained ordering. It refuses on enumeration overflow. The guarantee concerns kinematics at the destination, with exact tracking. It says nothing about collisions, trajectory agreement or imperfect servo tracking.

## A continuous allowance

For a single exchange write the difference between $T_iT_j$ and $T_jT_i$ as a rotation-matrix difference $E$ and translation difference $a$. Let $L$ sum the translation norms of all other factors, $\Omega$ sum their angular speeds, and $U$ sum their translation-speed norms plus $\Omega L$. Any suffix has center displacement at most $L$ and speed at most $U$ by the product rule. The common prefix can rotate at most at rate $\Omega$. Thus exchange effects on center position, orientation and speed obey

$$
d=\lVert a\rVert+\lVert E\rVert_2 L,\qquad
r=d_{SO(3)}(R_iR_j,R_jR_i),\qquad
v=\Omega d+\lVert\dot a\rVert+\lVert\dot E\rVert_2 L+\lVert E\rVert_2 U .
$$

Use $d,r$ at the endpoint, and $d_0,r_0,v_0$ at pickup. The change in scalar task errors is bounded per exchange by $d+d_0+0.085v_0$ meters and $r+r_0+0.65v_0$ radians. This follows from the triangle inequality, the unit vertical, bi-invariance of rotation distance and the rotation exponential's unit Lipschitz bound in rotation-vector norm (integrate the angular velocity along a straight segment, whose left Jacobian averages rotations). Sum over ambiguous pairs to bound any order change. These are conservative conditional bounds. They exclude uncertainty in fitted screws, gravity, measurement time and tracking. The [audit](audit.py) uses the first destination. The study never treats these allowances as confidence intervals.

## Weighing a sliding subtree

A pure slide $i$ has constant diagonal inertia and a height linear in its own travel. Under gravity, with fixed vertical projection $h_i$ of the slide velocity at the reference, its empty holding effort is $T_i^A=g h_i m_i$, where $m_i$ includes every moving descendant. The loaded increment is $g h_i m$. Hence

$$
\frac{T_i^A}{T_i^B-T_i^A}=\frac{m_i}{m}.
$$

An unknown constant multiplicative gain cancels. An additive offset in the numerator does not. The intercept here comes from position tracking under the specified implicit servo law. Positive link masses make this ratio strictly decrease down a run of slides. The implementation tests small diagonal gravity curvature and small self-inertia derivatives, and skips weak load projections. These are empirical classification rules. They can misclassify rotations. Sorting by weight can leave the original minimax class, so the stress test explicitly admits the selected order.

**Why exact anatomy can be impossible.** Take two orthogonal horizontal base slides with unit translations. In one mechanism put a mass $a>0$ on the first carriage along $x$ with downstream mass $b$ on the second along $y$. In another reverse the slides, retaining the same masses by depth. Their unladen motor inertias before armature are diagonal with entries $(a+b,b)$ and $(b,a+b)$. Add armatures $(c,c+a)$ and $(c+a,c)$ respectively for any $c>0$. Both total inertias are identical. The same terminal payload adds its mass to both diagonals. No gravity effort or velocity-dependent inertial force distinguishes them. With identical drives and initial states all port histories under all reference sequences coincide, even with adaptive control. The terminal pose is also identical. This construction lies in the general model class and need not occur under the parameter ranges of the random sampler. A universal claim to recover every anatomical order from these channels would be false.
