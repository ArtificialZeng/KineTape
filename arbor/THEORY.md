# What can one loaded path disambiguate?

## Model

A known carrier ends in a forest of relative rotations about a shared axis. All moving bodies considered here are axisymmetric with centers on that axis. In the ideal argument every rotor has positive axial inertia $I_v$. Its parent is either another rotor or the flange. Let $g_i\ne0$ be the signed physical radians per motor coordinate. The controller does not know the forest, inertias or scales. Each motor can have its own unknown positive reflected armature and viscous damping. No joint elasticity, cross-coupled actuators or other external wrenches. We assume enough independent motion to identify the coefficients below and a known or reconstructed flange orientation.

Let $H_{vi}=1$ when $i$ lies on the path to rotor $v$, inclusive. Put $D_i=\sum_{v:H_{vi}=1}I_v$, $J=H\,\mathrm{diag}(g)$, and let $\Omega$ denote the axial component of flange angular velocity. The part of kinetic energy involving shaft rates is obtained from

$$T_z=\tfrac12\sum_v I_v\left(\Omega+\sum_i J_{vi}\dot q_i\right)^2 + \tfrac12\sum_i A_i\dot q_i^2.$$

The remaining translational and transverse terms do not depend on the shaft coordinates or rates. Differentiating gives the measured empty effort model, allowing constant sensor offsets,

$$u=c\dot\Omega+M\ddot q+B\dot q+b,\qquad c_i=g_iD_i,\qquad M=J^\top\mathrm{diag}(I)J+\mathrm{diag}(A).$$

For distinct vertices $i,j$, incomparable subtrees give $M_{ij}=0$. If $i$ is an ancestor of $j$, then $M_{ij}=g_i g_j D_j=g_i c_j$. Positive inertias and nonzero gears give the converse for this family. The off-diagonal support is exactly the comparability graph of the rooted forest.

[Branch-induced sparsity in joint-space inertia](https://royfeatherstone.org/papers/sparseOSIM.pdf#page=4) and [the graph structure of rooted ancestor relations](https://graphclasses.org/classes/gc_327.html) are established results. Below we use **the values of the nonzero entries together with the carrier coefficients** to distinguish orders that have identical graph support.

## Proposition 1 · Unloaded reconstruction

With exact $c$ and off-diagonal $M$, the forest is determined **up to a possible flip at each disjoint rooted subtree of size two**. A subtree of size two consists of one vertex with just one child, which is a leaf. The statement is an upper bound on ambiguity. Additional parameter restrictions can further reduce it.

Take each connected component. A one-vertex component is settled. In a component of size at least three the root is the unique vertex $i$ with these two properties.

1. It is adjacent to every other vertex.
2. The quantities $M_{ij}/c_j$ are constant over every other $j$ in that component.

The root has value $g_i$ everywhere. A universal nonroot has an ancestor $a$. Its ratio there is $g_iD_i/D_a$. If it has a descendant, the ratio at that descendant is $g_i$, strictly different because $D_i<D_a$. If it has no descendant, universality forces all other vertices to be ancestors. There are at least two of them with strictly different subtree inertias. The ratios differ again. This proves uniqueness. Remove the root and recurse on connected components. Descendant inertias are unchanged by removal of ancestors. At size two there is one off-diagonal observation, so the constant-row test cannot orient the two vertices.

With $k$ such disjoint pairs this procedure emits $2^k$ alternatives. The proof does not assert that every alternative meets a specified numerical gain or armature range. In the presence of noise the code thresholds edges and uses minimum relative spread among universal vertices. The noiseless proof gives no finite-noise guarantee for that heuristic.

## Proposition 2 · The task path

A nonzero change of gravitational moment at a single selected surface gives the effective signed vector $a_i=g_iH_{vi}$ by [virtual work](../fulcrum/THEORY.md). All nonzero entries lie on one path. For each such entry,

$$\frac{c_i}{a_i}=D_i.$$

Strict positivity of each rotor inertia makes this value strictly decrease from ancestor to descendant. Sorting it in descending order identifies the **entire ordered working path and its terminal surface**. Unknown gear signs and magnitudes cancel. A common positive scaling error in $a$ also cancels from the ranking. This argument needs no off-diagonal threshold or prior knowledge of the number of active shafts.

The two signals provide complementary information. In a two-node subtree, if exactly one node is on the path, it is the parent. If both are on it, their ratios orient the pair. If neither participates, the static observation adds no ordering information for that pair.

## Proposition 3 · A sharp worst-case contact count

Consider a separate design problem in which a test can apply **one** informative point load to any chosen rotor, including internal rotors, and read its static difference vector. Assume exact empty coefficients as above. If the reconstruction has $k$ two-node subtrees, $k$ such tests always suffice for the complete topology. Apply one to either member of each pair, then use Proposition 2. If an earlier task already visited some pairs, count only untouched pairs.

There are physical instances requiring all $k$ tests, even with adaptive choice, arbitrary empty excitation and arbitrarily long unloaded observations. Here is one building block. Use two coincident shafts whose root and leaf have axial inertias 0.0009 and 0.0051. Set gains 0.85 and 1. The subtree values are 0.006 and 0.0051. Both carrier coefficients equal 0.0051. Choose the physical joint armature of each as $0.118/g_i^2-D_i$ and physical damping as $2/g_i^2$. Both are positive. In motor coordinates the common inertia matrix is

$$M=\begin{pmatrix}0.118&0.004335\\0.004335&0.118\end{pmatrix}.$$

Swap **which labeled motor occupies which role**. Keep the physical root and leaf parameters attached to the roles. The matrix, $c$, reflected damping, total axial inertia and remaining kinetic terms are invariant. Thus the complete empty equations for carrier and motor coordinates agree. Any causal empty controller starting from matching motor states and using the same randomness receives the same motor and flange histories. The two physical assignments have opposite labeled ancestor order. A load at the leaf instead returns $(0.85,1)$ or $(1,0.85)$ after normalization.

Attach $k$ independent copies directly to the flange. Their contributions add, so the $2^k$ labeled worlds have identical unloaded equations. One single-surface test can touch only one pair. A flip in any unvisited copy preserves the entire test transcript. Consequently fewer than $k$ cannot guarantee the full topology. A single informative task contact still orders its own path, independent of $k$.

The selectable-test assumption belongs to the counting theorem. The archived benchmark provides one fixed, hidden loaded surface. It does not let the robot select a different coupling at will. The sharp example uses unequal inertias, while the archived rotors have equal nominal inertias. A controller given that extra numerical prior could sometimes resolve additional alternatives.

## Implementation boundary

[The numerical witness](twins.py) runs two MuJoCo models for 4,096 identical torque steps and compares their labeled encoders. A separate static calculation projects the same point load at level and tilted configurations through each model. It uses the analytic $c$ of the construction. [The archive analysis](scan.py) estimates $c$ from measured unloaded histories and uses the controller's final provisional gain estimates, including a refusal. It has no access to the true parent list until scoring. The two studies answer different questions.
