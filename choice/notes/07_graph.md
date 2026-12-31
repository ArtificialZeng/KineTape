# What synchronized transfers identify

Fix a nontrivial motion cut $A|B$ before observing the wiring. Assume $H>0$, static linear response, and independently variable positive weights on each admissible support. During either free stroke, springs joining co-movers exert zero force. Thus
$$
y_i=a_i x_i+(x_i-H)c_i,\qquad
c_i=\sum_{j\text{ opposite }i}w_{ij}.
$$
Two distinct heights identify ground and incident cut sum. The slope is **not** generally $d_i$. Reprofiling the same cut adds nothing.

**Sharp one-cut boundary.** Universal diagonal recovery holds iff every possible edge crosses the cut. Sufficiency follows from $d_i=a_i+c_i$. Otherwise vary one admissible internal spring by $t>0$, fixing ground and all other weights. Both endpoint diagonals increase by $t$. All traces, topology, connectivity and bipartiteness remain unchanged. Without weight bounds, worst-case error is unbounded. Hence the union of possible edges must admit a common two-coloring. Individually bipartite realizations do not suffice. On three labeled vertices even the family of spanning paths defeats every fixed cut. Unknown weights or missing edges on a known checkerboard pose no such obstacle.

**Repartitioning between transfers.** For a known candidate graph with a proper $q$-coloring, $q\ge2$, isolate each of the first $q-1$ color classes against its complement once. An isolated vertex reads its entire weighted degree. A last-class vertex sums its $q-1$ readings, counting every edge exactly once. These transfers suffice even if an earlier arbitrary cut is discarded.

This count is worst-case sharp on $K_q$. With fewer cuts, choose nonzero $v$ orthogonal to the all-ones vector and every cut indicator. Every imposed displacement lies in their span. Adding $\epsilon vv^\top$ to the spring Laplacian preserves all responses and ground, yet changes the diagonal. Sufficiently small $\epsilon>0$ preserves strictly positive clique weights. Merely separating each edge once or more is insufficient.

**Full wiring.** The isolation readings also yield incident sums by neighbor color (obtain the omitted color by subtraction). They determine individual weights universally iff every two-color candidate subgraph is a forest. Peel leaves for uniqueness. An alternating perturbation around any bichromatic cycle preserves every reading. Singleton vertex colors always suffice.
