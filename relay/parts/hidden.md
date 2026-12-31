# One hidden spring node: at most seven parallel poses

Let B be the original grounded grid stiffness. Connect a free internal coordinate h to exactly the known nonempty patch S by springs c_i > 0 (zero elsewhere), with hidden ground stiffness g ≥ 0. Assume linear statics, no hidden load, and noiseless reactions. Put t = √(g + Σ c_i), u = c/t, U = Σ u_i. Equilibrium gives t²h = cᵀx, hence measured stiffness

    K = B + diag(c) − uuᵀ.

**Theorem.** Join distinct patch vertices in H when they are *not* candidate grid neighbors. If every component of H contains an odd cycle, at most seven nonadaptive poses identify K and u, independently of grid and patch size. Known g then identifies every spring. For strictly positive candidate grid weights, the graph condition is also necessary for unique spring recovery, even given K and g.

**Pilot.** H contains a triangle: an odd cycle is either triangular or has at least three vertices of one checkerboard color, which form a clique. Command the three triangle unit vectors separately. Each resulting column gives m_ij = −K_ij = u_i u_j on H. For triangle i,j,k obtain u_i = √(m_ij m_ik / m_jk), cyclically. Recover every other vertex touching the triangle in H by division. A missed vertex must be a grid neighbor of all three anchors. There is at most one: two distinct grid vertices share at most two grid neighbors. If missed, probe its unit vector; it has an H-neighbor already recovered. All choices depend only on geometry.

Also probe ones, row index and column index. Add u(uᵀx) to each response to obtain Dx for D = B + diag(c). Process vertices in row-major order, subtracting already determined symmetric entries. Remaining unknowns are diagonal, right and down entries where present; their three-pose signatures (1,row,column) are linearly independent.

**Physical ambiguity.** Recover w_ij = −D_ij on grid edges. Since g = t(t−U), known g fixes t = (U + √(U²+4g))/2, c = tu and a = K1 − (t−U)u. Unknown g leaves every t ≥ U with a > 0 indistinguishable. Known port-only floors and loads cannot break this ambiguity.

**Obstruction.** On a bipartite component multiply u by λ on one side and 1/λ on the other (including an isolated vertex). All H products persist. Recompute D = K + uuᵀ and the springs above; strict positivity persists near λ = 1. Zero grid weights can restrict this perturbation. Small anchor products amplify noise; the pose bound is not a stability guarantee.
