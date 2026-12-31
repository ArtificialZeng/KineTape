# Positive support loads from four corner groups

Use unit pitch and write $D=L-1$. In one pose let the $N$ carriers be all vertices of $\{0,\ldots,D\}^2$ whose coordinate residues modulo $p$ belong to a fixed nonempty motif of size $r$. Assume vertical load $W>0$, projected COM $c\in[b,D-b]^2$, and identical compressive pad capacity $C$.

Choose an integer $k\ge1$ with $2kp\le L$ and
$$d=p-1+(k-1)p/2<b.$$
For each residue pair, its vertices form a Cartesian grid. Take its first or last $k$ coordinates along each axis, forming four corner blocks. Union corresponding blocks over all residue pairs. The four groups are disjoint, each with $M=rk^2$ pads. Their centroids are the corners of a rectangle $R=[x_0,x_1]\times[y_0,y_1]$: each residue contributes equally, and its mean along either axis is independent of the other axis choice. The first coordinate is at most $p-1$ from the edge, with spacing $p$; likewise from the opposite edge. Thus $R$ contains $[d,D-d]^2$, giving COM margin at least $b-d$ inside the carrier hull.

Give every carrier $\epsilon W/N$, where $0<\epsilon<(b-d)/(D-d)$. With $\mu$ the mean carrier position, the remaining force must act at
$$z=(c-\epsilon\mu)/(1-\epsilon).$$
Since $\mu\in[0,D]^2$, each coordinate of $z$ lies strictly between $d$ and $D-d$. Set $u=(z_x-x_0)/(x_1-x_0)$ and $v=(z_y-y_0)/(y_1-y_0)$. Distribute $(1-\epsilon)W$ among the groups in proportions $(1-u,u)\otimes(1-v,v)$, uniformly within each group. These weights sum to one and interpolate $z$, so the forces satisfy $\sum_i f_i=W$ and $\sum_i f_i(s_i-c)=0$ at pad positions $s_i$, cancelling both tipping moments.

The exact peak is
$$W\left[\epsilon/N+(1-\epsilon)\max(u,1-u)\max(v,1-v)/M\right].$$
Requiring this peak not to exceed $C$ suffices; replacing both maxima by one certifies the entire box. The bound is sufficient, not necessary. This proves static feasibility, not that passive contacts realize the allocation.
