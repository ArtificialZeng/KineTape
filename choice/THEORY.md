# Which actions are decidable when the body is ambiguous?

We consider a known bipartite candidate graph. Grounds $a_i>0$ and edge weights $w_{ij}\ge 0$ are independent and unbounded above. Write $r_i=\sum_jw_{ij}$, $d_i=a_i+r_i$, $K_{ii}=d_i$ and $K_{ij}=-w_{ij}$ for adjacent vertices. Zero edges are allowed. Commands are vertical and tip weight is compensated. The ideal statements here assume exact tracking, a rigid level plate, known inertial and viscous terms, and fixed coefficients during observation.

## A single shared profile

In one half of a handoff every neighbor of a moving pad holds the plate at $H$. In the other half the groups reverse roles. During its free stroke pad $i$ has elastic response

$$
 y_i=d_i x_i-Hr_i .
$$

Any two distinct free positions give $d_i$ as a slope. A constant local effort offset cancels. Without offsets we also get $r_i$ from the intercept. A single scalar reading per pad at arbitrary prescribed positive heights is generally insufficient for all diagonals. Increase one edge by a small $t$, raise each endpoint diagonal by $Ht/x_i$ and adjust its ground accordingly. Every reading is unchanged. A lone sample at zero fails to see the independent ground there. This argument concerns point samples and arbitrary independent parameters. Known grounds, additional sensor channels or stronger priors change the question.

With unbiased data all remaining ambiguities are differences of edge assignments with zero incident sum at every vertex. Negating the rows on one side turns unsigned incidence into oriented incidence. Every such difference is a linear combination of alternating changes on even cycles, as can be seen by eliminating non-tree edges with their fundamental cycles, then stripping leaves. A fully populated open $L$ by $L$ grid has $(L-1)^2$ independent cycle directions in the interior. Missing edges and boundary weights may reduce feasible ambiguity.

## A peak decision that survives ambiguity

At the target let the nonempty support set $S$ be at height $h>0$, every other motor actively held at zero, and the fixed nonnegative pressure vector $p$ vanish off $S$. Pressure is a force in N. We evaluate

$$
 J(S,p)=\|hK\mathbf1_S+p\|_\infty .
$$

At a support the signed command is $p_i+h(a_i+\sum_{j\notin S}w_{ij})$. Outside, its magnitude is $h\sum_{j\in S}w_{ij}$. When distinct supports have graph distance at least three, supports never touch and no idle pad has two selected neighbors. Every idle effort is bounded by the selected endpoint's effort. Hence

$$
 J(S,p)=\max_{i\in S}(h d_i+p_i).
$$

All eligible actions can now be compared after the handoff, even if the eligibility mask is disclosed later. The full vector of commands can remain ambiguous. If the largest estimated diagonal error is at most $\epsilon$, every score differs by at most $h\epsilon$. The regret of minimizing estimated scores is at most $2h\epsilon$ by applying that inequality to the chosen and optimal plans. The experimental error is measured in hindsight. It is not an online certificate.

## Exact universal criterion for an arbitrary support set

For each vertex $i$ inspect every simple cycle through it. On that cycle compare membership in $S$ of its two immediate cycle neighbors. Require equality at

- every selected vertex, and
- every idle vertex having at least two candidate neighbors in $S$.

**Claim.** With unbiased ideal data, the peak for a fixed query is determined for every admissible body if and only if this test passes.

**Sufficiency.** Alternating perturbations cancel at every inspected row by the membership condition. The remaining idle rows have zero or one selected neighbor and are dominated by a selected row. The cycle decomposition completes the argument.

**Necessity.** If membership differs at a selected vertex, put large independent ground stiffness there so that it strictly dominates. Change weights alternately along that cycle by a sufficiently small amount around strictly positive values. Its partial sum changes and it stays dominant. If the violation is at an idle vertex, set two incident edges to selected neighbors to weight $W$ each, including the selected turn of the offending cycle. Keep all other weights and grounds positive and fixed. As $W$ grows the idle vertex requires $2hW$, up to bounded terms. Every other row needs at most $hW$ plus bounded terms. The same alternating change varies the peak while keeping all readouts fixed. These constructions prove a universal statement. A particular measured instance can still admit tighter bounds.

[Executable test](cycles.py) removes each inspected vertex and searches for a path from a selected neighbor to an idle neighbor. Closing that path gives a witness cycle. The simple implementation takes at most $O(|V|(|V|+|E|))$ time. On a 3×3 grid [two indistinguishable bodies](notes/01_adjacent.md) reverse the uniquely optimal supporting triangle when adjacency is allowed. The two peak pairs are (5,6) and (6,5). Floating unused pads [also defeat the formula](notes/10_resistance.md).

## A lower bound for any shared decision

Let $g_j(T)$ be the excess over the best static score for world $j$ at triangle $T$. Both worlds have identical initial machinery and task information but different physical changes. A policy that cannot condition its triangle on which world materialized must pay at least

$$
 B=\min_T \tfrac12[g_0(T)+g_1(T)]
$$

in mean regret for equiprobable siblings. This holds for randomized policies because their means are convex combinations of the listed costs. Even a designer who gets both true matrices in hindsight cannot lower this average with a shared choice. For a single deterministic triangle to be within a tolerance in both worlds requires $\min_T\max_jg_j(T)$ no larger than that tolerance. These bounds say nothing against a policy using different measurements, later replanning or additional support actions.

## Why static selection can fail in motion

Let $T$ have rows $(1,x_i-x_c,y_i-y_c)$ at the three contacts. It maps small translations and slopes to tip heights. The symmetric plate has moment per mass $I=((0.02L)^2+0.012^2)/3$. The rigid reflected inertia is

$$
 R=m_{tip}\mathrm{Id}+T^{-\top}\operatorname{diag}(m,mI,mI) T^{-1}.
$$

Narrow support triangles can amplify inertia. In an ideal linearization with contacts maintained and remaining tips clamped, the homogeneous integral servo has matrix polynomial

$$
 R s^3+42\mathrm{Id}\,s^2+(28000\mathrm{Id}+K_{SS})s+1260000\mathrm{Id}.
$$

Multiply a candidate null vector of unit norm on the left by its conjugate transpose. Each root must satisfy a scalar cubic with mass at most $\lambda_{max}(R)$ and proportional stiffness at least 28000. For a cubic with positive coefficients the Routh condition is that the product of the middle coefficients exceed the product of the outer ones. Thus $\lambda_{max}(R)<42\times28000/1260000$ kg suffices in this model, independently of the hidden springs. It is conservative. Freezing the integral removes the cubic term in the error dynamics after eliminating the constant bias. The resulting positive mass, damping and stiffness give asymptotic stability around the shifted equilibrium, with possible tracking bias.

The simulated plant has discrete feedback, soft unilateral contacts, and moving idle tips. This screen does not certify that plant or limit transients during recruitment. It is a preselection heuristic for simulation. The [continuous lift note](notes/09_dynamic.md) also excludes the clearance transient.
