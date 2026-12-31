# Exact triangle search by bounding the third tip

Assume a known vertical load $W>0$ through planar COM $g$, normal reactions only, minimum reaction $m\ge0$ per tip, $h\ge0$, and minimum grid distance $s\ge3$. Use exact rational arithmetic. Number the $n$ eligible tips and build a balanced spatial median tree with singleton leaves. Store each node’s bounding rectangle, largest index and minimum $d$.

For each sufficiently separated pair $A=i,B=j$, $i<j$, search the tree for $C=k>j$. Reject nodes with largest index $\le j$, or whose maximum Manhattan distance from either fixed tip is below $s$ (check rectangle corners separately for each tip).

Write $[X,Y]=\det(X-g,Y-g)$. Skip pairs with $[A,B]=0$ because strict interior is impossible. Set $\sigma=\operatorname{sign}[A,B]$ and

$$
(q_A,q_B,q_C)=\sigma([B,C],[C,A],[A,B]),\qquad D=\sum_r q_r.
$$

These are affine in $C$. Strict interior is equivalent to all $q_r>0$. Force and moment balance then give the unique reactions $p_r=Wq_r/D$.

Let $U$ be the best feasible peak found. Set $b_A=hd_i,b_B=hd_j,b_C=h\min_{\rm node}d$. Over the continuous rectangle maximize a common slack $t$ subject, for each tip $r$, to

$$
q_r\ge t,\qquad Wq_r\ge mD,\qquad (U-b_r)D-Wq_r\ge t.
$$

Omit the last inequalities until an incumbent exists. Prune if infeasible or the optimum is nonpositive. Indeed, every improving discrete triangle has $D>0$ and admits positive slack because the node underestimates the third tip’s baseline effort. Otherwise descend depth-first. At leaves check all constraints and update $U$ using the actual peak.

Every triple has one ordered representation, so exhaustion certifies optimality or infeasibility. Each linear program has constant size. At most $2n-1$ nodes per pair give $O(n^3)$ worst-case arithmetic operations and $O(n)$ storage, not a guaranteed subcubic speedup. Bit costs depend on input precision.
