# What must a robot still learn to allocate a job?

[Study](README.md) · [Exact enumeration](intervals.py) · [中文](../docs/ripple.zh-CN.md)

Consider a fixed-base forest of independent hinges and one measured task point. Suppose its **entire** path from the base is known, in order $p_1,\ldots,p_m$. Additional joints are called side joints. A pair is comparable when one belongs to the other's ancestor chain. The **depth** $d_h$ of side joint $h$ counts its ancestors on the path. Depth zero allows a separate root.

Condition on the measured task motion and use inverse dynamics. Side motion can affect only the first $d_h$ equations of that path, since the kinetic and potential energies below any later joint exclude the side subtree. The downstream equations still depend on the motion of path ancestors. This uses [branch-induced inertia sparsity](https://doi.org/10.1177/0278364905054928) and the absence of extra contacts, transmissions or base motion linking the branches. The [previous calculation](../bough/THEORY.md) selects a cut $k$ by requiring sufficient load sensitivity in the remaining suffix. The permitted jobs are exactly $d_h\le k$ **under the rule that every potentially contaminated row must be discarded**. Physically some couplings may vanish. Fix the path and cut throughout the following results.

## 1. Exact ambiguity with missing comparisons

Suppose a feasible record of pair comparisons. Each entry is positive (known comparable), negative (known incomparable) or unknown. No prescribed degree, depth distribution, or additional constraints on the forest. Take connected components $C$ of the positive **side to side** comparisons. Define

$$
L_C=\max(\{0\}\cup\{j:\exists h\in C,\ h\sim p_j\text{ observed}\}),\quad
U_C=\min(\{m\}\cup\{j-1:\exists h\in C,\ h\not\sim p_j\text{ observed}\}).
$$

**Claim.** The possible depth vectors are exactly the Cartesian product of the integer intervals $[L_C,U_C]$, with one shared depth per component. Thus the possible allocations form a Boolean cube, with one free bit per component satisfying $L_C\le k<U_C$.

**Proof.** Two comparable side joints share their path ancestors because the known path cannot contain a side joint. Their common path ancestors form a prefix. This gives the necessary component equalities and bounds. For sufficiency, start with any witness forest. Restrict its ancestor relation to each component, skipping omitted joints, and choose the closest remaining ancestor as parent. The induced forest has one root because its comparability graph is connected. All comparisons internal to the component survive. Attach its root directly to the desired path joint or to the fixed base for depth zero. Different components are mutually incomparable in this construction, satisfying every observed negative comparison across them. No positive comparison crosses components. The interval bounds satisfy all path comparisons. Every choice works simultaneously. ∎

An immediate consequence is a precise stopping rule with **reliable comparisons**. Stop as soon as no interval straddles the cut. If $a$ components straddle it, the exact worst-case number of additional error-free yes/no pair queries to recover the entire allocation is $a$. Query a representative of each ambiguous component against $p_{k+1}$ (there is no ambiguity if $k=m$). Conversely, $2^a$ allocations require at least $a$ binary answers in the worst case, even adaptively. If forced to act without any query, the largest uniformly permitted subset consists of the components with $U_C\le k$.

For example with a six-joint path and $k=3$, a positive comparison to joint 1 and a negative one to joint 4 suffice to admit a branch. Its exact attachment may still be 1, 2 or 3. Conversely a positive comparison to joint 4 excludes a branch without locating it further.

[Enumeration](intervals.py) lists every labeled forest with a fixed path of two ports and three extra ports, and every partial comparable/incomparable record they can generate. It verifies both the feasible depth set and the number of distinct allocations at both nontrivial cuts, over 108 forests and 9,168 feasible records. There are 7,344 ambiguous record/cut combinations. This is a small finite check accompanying the general proof.

## 2. Distance to a change of action

Actual data give heuristic scores, without reliable negative comparisons. The simulated policy thresholds each pair score at $s>1$ to infer a positive edge, and treats missing edges as absent. Within each view it takes the deepest positive path hit of each side component. It admits a joint only if every view permits it.

For each side joint $h$, let $b_h$ be the maximum, over views and paths from $h$ through zero or more other side joints to a path joint **after** $k$, of the minimum score along that route. A route must stay within one view. This is a widest-path computation. Then

$$
h\text{ admitted}\iff b_h\le1,\qquad
r_*=\min_h |1-b_h|.
$$

**Claim.** With a nonempty side set and $k<m$, $r_*$ is the exact infimum of the maximum entrywise score change that alters at least one decision. Indeed a path survives the threshold precisely when all its edges exceed it. Min and max are nonexpansive in the maximum norm, giving the lower bound. To cross the closest boundary, uniformly add the distance plus an arbitrarily small amount, or subtract the distance, clipping below at zero. This preserves symmetry. The strict threshold explains the infimum. ∎

The [packet audit](audit.py) computes this distance for the actual decisions. It is a sensitivity in **score space** with order, time and cut fixed. A sensor perturbation need not realize these score changes. A large margin can accompany a wrong physical model.

## 3. How the scores are obtained

Within an 80 ms interval, fit measured effort to measured acceleration, time times acceleration, velocity and a cubic drift. Position differences use the semi-implicit step convention. Smooth both sides identically and skip boundary samples. If the resulting design has full rank, the local model is exact and the measurements noiseless, least squares recovers the central inertia even with simultaneous accelerations. This follows by left inversion. In the actual model inertia is nonlinear in configuration, the speed terms need not be linear, feedback correlates measurements and smoothing induces dependence. Symmetrize the two estimates per pair using inverse squared residual scales and pool across windows. The [scores](metric.py) combine median scaled magnitude and persistence of the signed mean. Their thresholds are empirical.

For equal side neighborhoods, the direction test compares fitted changes of $M_{ii}$ and $M_{ij}$ with respect to $q_j$ against the reverse direction. In the exact hinge forest both derivatives vanish if $j$ is upstream of $i$, by common rotation of all contributing links. In the other direction one or both can vary. An affine fit on a short trajectory has no guaranteed derivative accuracy. Orientation of these side pairs never enters the allocation rule.

The first result assumes valid comparisons. The second describes the implemented threshold rule exactly. Neither supplies a guarantee for physical success with noisy inputs. In particular, 114017 has agreement across all three views and an incorrect physical depth.
