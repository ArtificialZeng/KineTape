# Exact correction of own-color erasures

Let $c:V\to\{1,2,3,4\}$ be proper, with every two-color induced graph a forest **including isolated vertices**. Write $P_{ia}=1_{c(i)=a}$ and $X=DPC$, where $C=2I-J$ ($J$ all ones) and $D=\operatorname{diag}(s_i)$ has known positive amplitudes. Taking $s_i=h$ on carriers $S$ and $s_i<h$ elsewhere realizes exactly the erasures $(i,c(i))$, $i\in S$. Assume feasible supports; this criterion concerns identification only.

For each $a<b$ and each component $T$ on colors $a,b$, form the row

$$H_{(ab,T),i}=1_{i\in T}(1_{c(i)=a}-1_{c(i)=b}).$$

Write $H_S$ for the columns indexed by $S$. **Correction is equivalent to $\operatorname{rank}_{\mathbb R}H_S=|S|$.**

## Kernel isomorphism

For a symmetric grid-supported perturbation set $B=D\Delta K D$, $z_i=B_{ii}$ and $u_{ij}=-B_{ij}$. Its retained readings vanish iff $D\Delta K X=BPC$ has row $t_i e_{c(i)}^\top$, with $t_i=0$ outside $S$. Multiplying by $C^{-1}=C/4$ and using properness gives equivalently

$$z_i=t_i/4,\qquad \sum_{j\sim i:\ c(j)=b}u_{ij}=z_i\quad(b\ne c(i)).$$

On each $T$, multiply the vertex equations by the corresponding row signs. Each edge now contributes once positively and once negatively, so consistency requires $H_S z_S=0$. Conversely, extend any such $z_S$ by zero. On each tree, leaf elimination uniquely fixes the incident edge and subtracts its value from the neighbor's demand. The signed balance persists, forcing the last demand to vanish. A singleton thus forces $z_i=0$.

Every edge belongs to exactly one tree. Hence $z_S\mapsto D^{-1}BD^{-1}$ bijects $\ker H_S$ linearly onto the retained measurement kernel. The physical increments are $\Delta w_{ij}=u_{ij}/(s_i s_j)$ and $\Delta a_i=z_i/s_i^2-\sum_{j\sim i}\Delta w_{ij}$. Any nonzero ambiguity survives small scaling at strictly positive weights and grounds, proving failure of uniform identification.

## Rank and matroid

The retained map has rank $|V|+|E|-|S|+\operatorname{rank}H_S$. Each site joins three component rows as a signed hyperedge. Correctable sets are the independent sets of the real column matroid of $H$; circuits are minimal uncorrectable sets.

Within a row, opposite colors cancel equal coefficients; same colors cancel opposite coefficients. Equivalently, correction requires some ordered set of $|S|$ rows whose square minor has nonzero determinant. By Leibniz expansion each perfect matching contributes its permutation sign **times** its incidence-sign product. Count the signed sum, not just matching existence.
