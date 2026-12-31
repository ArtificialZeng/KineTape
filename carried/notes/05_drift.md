# Static port offsets under load

Assume the four original poses identify $K$ when offsets are known. On every retained reading $y_i=(Kx)_i+b_i$, the same unknown $b_i$ persists across poses. A discarded reading supplies no equation.

**Lower bound.** If any port has constant displacement $u$ whenever read, changing $(a_i,b_i)$ by $(t,-ut)$ leaves all data unchanged for small $t$. This applies to the constant Walsh color if its only exceptions are discarded lifts. At least one extra pose is then necessary; if every admissible extension preserves this constancy, identification is impossible.

**One extra pose.** Choose a COM-spanning support $S$ with disjoint closed neighborhoods. Set $x=h\mathbf1_S$ (zero retraction level assumed feasible). Outside $N[S]$ the reading is exactly $b_i$.

Let $Q$ be the invertible matrix of actual four-slot displacement templates, one row per color, and $d=\mathbf1^TQ^{-1}$. Use the following identity only at fully observed rows whose closed neighborhoods follow the templates without overrides. For proper coloring $p$,

$$M_{ik}=(y_i^{1:4}Q^{-1})_k=\sum_{v:p(v)=k}K_{iv}+b_i d_k.$$

For each such center $s\in S$, put $A=p(s)$ and require $1-hd_A\ne0$. At any such neighbor $j$ that is a leaf toward $A$ (only $s$ has color $A$ among its neighbors),

$$y_j^5-hM_{jA}=(1-hd_A)b_j.$$

Thus recover $b_j$ and $K_{sj}=K_{js}$. Require one incident color $B$ with $d_B\ne0$ whose edges are all recovered this way. Subtract their sum from $M_{sB}$ and divide by $d_B$ to obtain $b_s$. If each remaining neighbor color has at most one unresolved edge, subtraction from the corrected center sums gives every missing $K_{sj}$, hence $b_j=y_j^5-hK_{js}$. Debias the original readings and reuse the original inversion.

For standard affine Walsh templates only the constant color has nonzero $d_k$. Thus a nonconstant center with distinct neighbor colors and a constant-color leaf suffices locally. The original carrier condition alone does not guarantee these new witnesses.

**Fallback.** Two COM-spanning supports with mutually disjoint closed neighborhoods suffice regardless of coding: apply the same indicator pose to each. Every port reads its offset directly at least once.

**Exact minimality test.** Let $Z$ span the original retained design's nullspace in $(a,w,b)$ coordinates, with independent columns. An added pose with retained design $D(x)$ suffices iff $D(x)Z$ has full column rank: otherwise a small null perturbation survives at strictly positive parameters. For each admissible support, if free heights range over an open set, test whether any maximal column minor is a nonzero polynomial. If none is for any support and the fallback exists, two extras are optimal.
